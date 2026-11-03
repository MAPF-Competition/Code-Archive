#include "MAPFPlanner.h"

#include <Entry.h>

#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <queue>
#include <random>
#include <unordered_set>

// default planner includes
#include "ExperimentConfig.h"
#include "const.h"
#include "flow.h"
#include "HighwayFlow.h"
#include "heuristics.h"
#include "pibt.h"
#include "planner.h"
#include "utils.h"

extern void sigint_handler(int);

namespace
{

struct OrzPlannerBox
{
    int min_row;
    int max_row;
    int min_col;
    int max_col;
};

struct SingleLaneBridgeLayout
{
    bool valid = false;
    int bridge_row = -1;
    int left_room_max_col = -1;
    int right_room_min_col = -1;
};

struct RoomDoorLayout
{
    bool valid = false;
    int door_row = -1;
    int wall_col = -1;
    int left_room_max_col = -1;
    int right_room_min_col = -1;
};

struct RoomDoorUpDownLayout
{
    bool valid = false;
    int wall_row = -1;
    int door_col = -1;
    int top_room_max_row = -1;
    int bottom_room_min_row = -1;
};

constexpr int ROOM_C_DOOR_ROW = 16;
constexpr int ROOM_C_DOOR_COL = 1;
constexpr int ROOM_C_VOTE_BUFFER_ROW_RADIUS = 8;
constexpr int ROOM_C_VOTE_BUFFER_COL_MAX = 9;
constexpr int ROOM_C_CONTROL_BUFFER_ROW_RADIUS = 4;
constexpr int ROOM_C_CONTROL_BUFFER_COL_MAX = 5;
constexpr double ROOM_C_DOWN_PRIORITY_DELTA = 1000.0;
constexpr int ROOM_A_DOOR_ROW = 20;
constexpr int ROOM_A_DOOR_COL = 32;
constexpr int ROOM_A_BUFFER_MIN_ROW = 17;
constexpr int ROOM_A_VOTE_BUFFER_ROW_RADIUS = 8;
constexpr int ROOM_A_VOTE_BUFFER_COL_RADIUS = 8;
constexpr int ROOM_A_CONTROL_BUFFER_ROW_RADIUS = 4;
constexpr int ROOM_A_CONTROL_BUFFER_COL_RADIUS = 4;
constexpr double ROOM_A_RIGHT_PRIORITY_DELTA = 1000.0;
constexpr bool ENABLE_ROOM_A_TIDAL_PRIORITY = false;
constexpr int ROOM_PARTITION_SIZE = 16;
constexpr int ROOM_PARTITION_COUNT = 4;
constexpr int ROOM_REGION_COUNT = ROOM_PARTITION_COUNT * ROOM_PARTITION_COUNT;

std::unordered_map<const MAPFPlanner*, std::vector<double>> effective_priority_debug_state_by_planner;
std::unordered_map<const MAPFPlanner*, std::vector<int>> effective_priority_debug_goal_locs_by_planner;

nlohmann::ordered_json debug_loc_json(const SharedEnvironment* env, int loc)
{
    nlohmann::ordered_json item;
    item["loc"] = loc;
    if (env != nullptr && loc >= 0 && loc < static_cast<int>(env->map.size()) && env->cols > 0)
    {
        item["row"] = loc / env->cols;
        item["col"] = loc % env->cols;
    }
    else
    {
        item["row"] = -1;
        item["col"] = -1;
    }
    return item;
}

std::string debug_action_name(Action action)
{
    switch (action)
    {
    case Action::FW:
        return "FW";
    case Action::CR:
        return "CR";
    case Action::CCR:
        return "CCR";
    case Action::W:
        return "W";
    case Action::NA:
        return "NA";
    default:
        return "UNKNOWN";
    }
}

int debug_planner_timestep(const SharedEnvironment* env, int override_timestep)
{
    if (override_timestep >= 0)
    {
        return override_timestep;
    }
    if (env == nullptr)
    {
        return -1;
    }
    return env->system_timestep;
}

bool room_c_window_contains(int row, int col)
{
    return row >= ROOM_C_DOOR_ROW - 8 &&
           row <= ROOM_C_DOOR_ROW + 8 &&
           col >= 0 &&
           col <= ROOM_C_DOOR_COL + 8;
}

bool room_c_bottom_vote_buffer_contains(int row, int col)
{
    return row >= ROOM_C_DOOR_ROW + 1 &&
           row <= ROOM_C_DOOR_ROW + ROOM_C_VOTE_BUFFER_ROW_RADIUS &&
           col >= 0 &&
           col <= ROOM_C_VOTE_BUFFER_COL_MAX;
}

bool room_c_top_vote_buffer_contains(int row, int col)
{
    return row >= ROOM_C_DOOR_ROW - ROOM_C_VOTE_BUFFER_ROW_RADIUS &&
           row <= ROOM_C_DOOR_ROW - 1 &&
           col >= 0 &&
           col <= ROOM_C_VOTE_BUFFER_COL_MAX;
}

bool room_c_vote_buffer_contains(int row, int col)
{
    return room_c_top_vote_buffer_contains(row, col) ||
           room_c_bottom_vote_buffer_contains(row, col);
}

bool room_c_bottom_control_buffer_contains(int row, int col)
{
    return row >= ROOM_C_DOOR_ROW + 1 &&
           row <= ROOM_C_DOOR_ROW + ROOM_C_CONTROL_BUFFER_ROW_RADIUS &&
           col >= 0 &&
           col <= ROOM_C_CONTROL_BUFFER_COL_MAX;
}

bool room_c_top_control_buffer_contains(int row, int col)
{
    return row >= ROOM_C_DOOR_ROW - ROOM_C_CONTROL_BUFFER_ROW_RADIUS &&
           row <= ROOM_C_DOOR_ROW - 1 &&
           col >= 0 &&
           col <= ROOM_C_CONTROL_BUFFER_COL_MAX;
}

bool room_c_door_contains(int row, int col)
{
    return row == ROOM_C_DOOR_ROW && col == ROOM_C_DOOR_COL;
}

bool room_c_reverse_buffer_contains(int preferred_direction, int row, int col)
{
    if (room_c_door_contains(row, col))
    {
        return preferred_direction != 0;
    }
    if (preferred_direction > 0)
    {
        return room_c_bottom_control_buffer_contains(row, col);
    }
    if (preferred_direction < 0)
    {
        return room_c_top_control_buffer_contains(row, col);
    }
    return false;
}

int room_c_clearance_score(int row, int col)
{
    return std::abs(row - ROOM_C_DOOR_ROW) + std::abs(col - ROOM_C_DOOR_COL);
}

int room_c_path_crossing_direction(const std::vector<int>& path, int cols)
{
    if (cols <= 0 || path.size() < 2)
    {
        return 0;
    }

    for (size_t i = 1; i < path.size(); i++)
    {
        const int prev = path[i - 1];
        const int curr = path[i];
        if (prev < 0 || curr < 0)
        {
            continue;
        }

        const int prev_row = prev / cols;
        const int prev_col = prev % cols;
        const int curr_row = curr / cols;
        const int curr_col = curr % cols;
        if (prev_col != ROOM_C_DOOR_COL || curr_col != ROOM_C_DOOR_COL)
        {
            continue;
        }

        const bool crosses_door_edge =
            (prev_row == ROOM_C_DOOR_ROW && std::abs(curr_row - ROOM_C_DOOR_ROW) == 1) ||
            (curr_row == ROOM_C_DOOR_ROW && std::abs(prev_row - ROOM_C_DOOR_ROW) == 1);
        if (!crosses_door_edge)
        {
            continue;
        }

        if (curr_row > prev_row)
        {
            return 1;
        }
        if (curr_row < prev_row)
        {
            return -1;
        }
    }

    return 0;
}

bool room_a_right_vote_buffer_contains(int row, int col)
{
    return row >= ROOM_A_BUFFER_MIN_ROW &&
           row <= ROOM_A_DOOR_ROW + ROOM_A_VOTE_BUFFER_ROW_RADIUS &&
           col >= ROOM_A_DOOR_COL + 1 &&
           col <= ROOM_A_DOOR_COL + ROOM_A_VOTE_BUFFER_COL_RADIUS;
}

bool room_a_left_vote_buffer_contains(int row, int col)
{
    return row >= ROOM_A_BUFFER_MIN_ROW &&
           row <= ROOM_A_DOOR_ROW + ROOM_A_VOTE_BUFFER_ROW_RADIUS &&
           col >= ROOM_A_DOOR_COL - ROOM_A_VOTE_BUFFER_COL_RADIUS &&
           col <= ROOM_A_DOOR_COL - 1;
}

bool room_a_vote_buffer_contains(int row, int col)
{
    return room_a_left_vote_buffer_contains(row, col) ||
           room_a_right_vote_buffer_contains(row, col);
}

bool room_a_right_control_buffer_contains(int row, int col)
{
    return row >= ROOM_A_BUFFER_MIN_ROW &&
           row <= ROOM_A_DOOR_ROW + ROOM_A_CONTROL_BUFFER_ROW_RADIUS &&
           col >= ROOM_A_DOOR_COL + 1 &&
           col <= ROOM_A_DOOR_COL + ROOM_A_CONTROL_BUFFER_COL_RADIUS;
}

bool room_a_left_control_buffer_contains(int row, int col)
{
    return row >= ROOM_A_BUFFER_MIN_ROW &&
           row <= ROOM_A_DOOR_ROW + ROOM_A_CONTROL_BUFFER_ROW_RADIUS &&
           col >= ROOM_A_DOOR_COL - ROOM_A_CONTROL_BUFFER_COL_RADIUS &&
           col <= ROOM_A_DOOR_COL - 1;
}

bool room_a_door_contains(int row, int col)
{
    return row == ROOM_A_DOOR_ROW && col == ROOM_A_DOOR_COL;
}

bool room_a_reverse_buffer_contains(int preferred_direction, int row, int col)
{
    if (room_a_door_contains(row, col))
    {
        return preferred_direction != 0;
    }
    if (preferred_direction > 0)
    {
        return room_a_left_control_buffer_contains(row, col);
    }
    if (preferred_direction < 0)
    {
        return room_a_right_control_buffer_contains(row, col);
    }
    return false;
}

int room_a_clearance_score(int row, int col)
{
    return std::abs(row - ROOM_A_DOOR_ROW) + std::abs(col - ROOM_A_DOOR_COL);
}

int room_a_path_crossing_direction(const std::vector<int>& path, int cols)
{
    if (cols <= 0 || path.size() < 2)
    {
        return 0;
    }

    for (size_t i = 1; i < path.size(); i++)
    {
        const int prev = path[i - 1];
        const int curr = path[i];
        if (prev < 0 || curr < 0)
        {
            continue;
        }

        const int prev_row = prev / cols;
        const int prev_col = prev % cols;
        const int curr_row = curr / cols;
        const int curr_col = curr % cols;
        if (prev_row != ROOM_A_DOOR_ROW || curr_row != ROOM_A_DOOR_ROW)
        {
            continue;
        }

        const bool crosses_door_edge =
            (prev_col == ROOM_A_DOOR_COL && std::abs(curr_col - ROOM_A_DOOR_COL) == 1) ||
            (curr_col == ROOM_A_DOOR_COL && std::abs(prev_col - ROOM_A_DOOR_COL) == 1);
        if (!crosses_door_edge)
        {
            continue;
        }

        if (curr_col > prev_col)
        {
            return 1;
        }
        if (curr_col < prev_col)
        {
            return -1;
        }
    }

    return 0;
}

int room_partition_index(int coord)
{
    if (coord < 0)
    {
        return -1;
    }
    return std::min(ROOM_PARTITION_COUNT - 1, coord / ROOM_PARTITION_SIZE);
}

int room_region_id_from_row_col(int row, int col)
{
    const int rr = room_partition_index(row);
    const int cc = room_partition_index(col);
    if (rr < 0 || cc < 0)
    {
        return -1;
    }
    return rr * ROOM_PARTITION_COUNT + cc;
}

SingleLaneBridgeLayout detect_single_lane_bridge_layout(const SharedEnvironment* env)
{
    SingleLaneBridgeLayout layout;
    if (env == nullptr || env->rows < 5 || env->cols < 9 ||
        static_cast<int>(env->map.size()) < env->rows * env->cols ||
        env->rows > 32 || env->cols > 64)
    {
        return layout;
    }

    layout.bridge_row = env->rows / 2;
    const int center_col = env->cols / 2;
    int left_room_max_col = -1;
    int right_room_min_col = env->cols;
    for (int row = 0; row < env->rows; row++)
    {
        if (row == layout.bridge_row)
        {
            continue;
        }
        for (int col = 0; col < env->cols; col++)
        {
            if (env->map[row * env->cols + col] != 0)
            {
                continue;
            }
            if (col < center_col)
            {
                left_room_max_col = std::max(left_room_max_col, col);
            }
            else if (col > center_col)
            {
                right_room_min_col = std::min(right_room_min_col, col);
            }
        }
    }

    if (left_room_max_col < 0 || right_room_min_col >= env->cols ||
        right_room_min_col - left_room_max_col <= 1)
    {
        return layout;
    }

    for (int col = left_room_max_col + 1; col < right_room_min_col; col++)
    {
        if (env->map[layout.bridge_row * env->cols + col] != 0)
        {
            return layout;
        }
    }

    layout.left_room_max_col = left_room_max_col;
    layout.right_room_min_col = right_room_min_col;
    layout.valid = true;
    return layout;
}

RoomDoorLayout detect_room_door_layout(const SharedEnvironment* env)
{
    RoomDoorLayout layout;
    if (env == nullptr || env->rows < 5 || env->cols < 9 ||
        static_cast<int>(env->map.size()) < env->rows * env->cols ||
        env->rows > 32 || env->cols > 64)
    {
        return layout;
    }

    const int wall_col = env->cols / 2;
    int door_row = -1;
    int open_in_wall = 0;
    int blocked_in_wall = 0;
    for (int row = 1; row < env->rows - 1; row++)
    {
        const int loc = row * env->cols + wall_col;
        if (env->map[loc] == 0)
        {
            const bool has_left = wall_col > 0 && env->map[row * env->cols + wall_col - 1] == 0;
            const bool has_right = wall_col + 1 < env->cols && env->map[row * env->cols + wall_col + 1] == 0;
            if (has_left && has_right)
            {
                door_row = row;
                open_in_wall++;
            }
        }
        else
        {
            blocked_in_wall++;
        }
    }

    if (open_in_wall != 1 || blocked_in_wall < env->rows / 2)
    {
        return layout;
    }

    layout.valid = true;
    layout.door_row = door_row;
    layout.wall_col = wall_col;
    layout.left_room_max_col = wall_col - 1;
    layout.right_room_min_col = wall_col + 1;
    return layout;
}

RoomDoorUpDownLayout detect_room_door_up_down_layout(const SharedEnvironment* env)
{
    RoomDoorUpDownLayout layout;
    if (env == nullptr || env->rows < 9 || env->cols < 5 ||
        static_cast<int>(env->map.size()) < env->rows * env->cols ||
        env->rows > 64 || env->cols > 32)
    {
        return layout;
    }

    const int wall_row = env->rows / 2;
    int door_col = -1;
    int open_in_wall = 0;
    int blocked_in_wall = 0;
    for (int col = 1; col < env->cols - 1; col++)
    {
        const int loc = wall_row * env->cols + col;
        if (env->map[loc] == 0)
        {
            const bool has_top = wall_row > 0 && env->map[(wall_row - 1) * env->cols + col] == 0;
            const bool has_bottom = wall_row + 1 < env->rows && env->map[(wall_row + 1) * env->cols + col] == 0;
            if (has_top && has_bottom)
            {
                door_col = col;
                open_in_wall++;
            }
        }
        else
        {
            blocked_in_wall++;
        }
    }

    if (open_in_wall != 1 || blocked_in_wall < env->cols / 2)
    {
        return layout;
    }

    layout.valid = true;
    layout.wall_row = wall_row;
    layout.door_col = door_col;
    layout.top_room_max_row = wall_row - 1;
    layout.bottom_room_min_row = wall_row + 1;
    return layout;
}

const std::array<OrzPlannerBox, 6>& get_orz_planner_bottlenecks()
{
    static const std::array<OrzPlannerBox, 6> bottlenecks = {{
        {192, 223, 672, 735},
        {96, 127, 736, 767},
        {416, 447, 576, 607},
        {544, 575, 960, 1023},
        {480, 511, 608, 639},
        {480, 511, 1088, 1119},
    }};
    return bottlenecks;
}

bool loc_in_orz_planner_box(int loc, int cols, const OrzPlannerBox& box)
{
    const int row = loc / cols;
    const int col = loc % cols;
    return row >= box.min_row && row <= box.max_row &&
           col >= box.min_col && col <= box.max_col;
}

int get_extra_pibt_weight(const std::vector<std::vector<int>>& extra_weights,
                          const SharedEnvironment* env,
                          int from,
                          int to)
{
    if (from < 0 || to < 0 || from >= static_cast<int>(extra_weights.size()))
    {
        return 0;
    }
    const int d = DefaultPlanner::get_d(to - from, env);
    if (d < 0 || d >= static_cast<int>(extra_weights[from].size()))
    {
        return 0;
    }
    return extra_weights[from][d];
}

bool causal_pibt_with_extra_weights(int curr_id,
                                    int higher_id,
                                    std::vector<State>& prev_states,
                                    std::vector<State>& next_states,
                                    std::vector<int>& prev_decision,
                                    std::vector<int>& decision,
                                    std::vector<bool>& occupied,
                                    DefaultPlanner::TrajLNS& lns,
                                    const std::vector<std::vector<int>>& extra_weights)
{
    assert(next_states[curr_id].location == -1);
    int prev_loc = prev_states[curr_id].location;
    int prev_orientation = prev_states[curr_id].orientation;
    int next[4] = {prev_loc + 1, prev_loc + lns.env->cols, prev_loc - 1, prev_loc - lns.env->cols};
    int orien_next_v = next[prev_orientation];

    assert(prev_loc >= 0 && prev_loc < lns.env->map.size());

    if (higher_id == -1)
    {
        occupied[prev_loc] = true;
    }

    std::vector<int> neighbors;
    std::vector<DefaultPlanner::PIBT_C> successors;
    DefaultPlanner::getNeighborLocs(&(lns.neighbors), neighbors, prev_loc);
    for (auto& neighbor : neighbors)
    {
        assert(DefaultPlanner::validateMove(prev_loc, neighbor, lns.env));

        int min_heuristic = DefaultPlanner::get_gp_h(lns, curr_id, neighbor);
        min_heuristic += get_extra_pibt_weight(extra_weights, lns.env, prev_loc, neighbor);
        successors.emplace_back(neighbor, min_heuristic, -1, rand());
    }

    int wait_heuristic = DefaultPlanner::get_gp_h(lns, curr_id, prev_loc);
    successors.emplace_back(prev_loc, wait_heuristic, -1, rand());

    std::sort(successors.begin(), successors.end(),
        [&](DefaultPlanner::PIBT_C& a, DefaultPlanner::PIBT_C& b)
        {
            if (a.heuristic == b.heuristic)
            {
                if (a.location == orien_next_v && b.location != orien_next_v)
                    return true;
                if (a.location != orien_next_v && b.location == orien_next_v)
                    return false;
                return a.tie_breaker < b.tie_breaker;
            }
            return a.heuristic < b.heuristic;
        });

    for (auto& next_candidate : successors)
    {
        if (occupied[next_candidate.location] && !(higher_id == -1 && prev_loc == next_candidate.location))
            continue;
        assert(DefaultPlanner::validateMove(prev_loc, next_candidate.location, lns.env));

        if (next_candidate.location == -1)
            continue;
        if (decision[next_candidate.location] != -1)
            continue;
        if (higher_id != -1 && prev_decision[next_candidate.location] == higher_id)
            continue;

        next_states.at(curr_id) = State(next_candidate.location, -1, -1);
        decision.at(next_candidate.location) = curr_id;

        if (prev_decision.at(next_candidate.location) != -1 &&
            next_states.at(prev_decision.at(next_candidate.location)).location == -1)
        {
            int lower_id = prev_decision.at(next_candidate.location);
            if (!causal_pibt_with_extra_weights(lower_id, curr_id, prev_states, next_states,
                                                prev_decision, decision, occupied, lns, extra_weights))
            {
                continue;
            }
        }

        return true;
    }

    next_states.at(curr_id) = State(prev_loc, -1, -1);
    decision.at(prev_loc) = curr_id;
    return false;
}

}

/**
 * Initialises the MAPF planner with a given time limit for preprocessing.
 *
 * This uses the default planner initialization state.
 *
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 */
void MAPFPlanner::initialize(int preprocess_time_limit)
{
    if (env != nullptr && ExperimentConfig::should_skip_map(env->rows, env->cols, env->map))
    {
        std::cout << "MAPFPlanner skips map by ExperimentConfig::RUN_MAPS/SKIP_MAPS: map="
                  << (env == nullptr ? "" : env->map_name)
                  << ", rows="
                  << (env == nullptr ? -1 : env->rows)
                  << ", cols=" << (env == nullptr ? -1 : env->cols)
                  << ", category="
                  << ExperimentConfig::classify_map_by_shape(env->rows, env->cols, env->map)
                  << std::endl;
        sigint_handler(1);
        return;
    }
    int limit = preprocess_time_limit
        - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count()
        - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    if (path_planning_method == "default_planner")
    {
        DefaultPlanner::initialize(limit, env);
        return;
    }

    assert(env->num_of_agents != 0);

    priorities.resize(env->num_of_agents);
    decision.resize(env->map.size(), -1);
    prev_states.resize(env->num_of_agents);
    next_states.resize(env->num_of_agents);
    decided.resize(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));
    occupied.resize(env->map.size(), false);
    checked.resize(env->num_of_agents, false);
    ids.resize(env->num_of_agents);
    require_guide_path.resize(env->num_of_agents, false);
    for (int i = 0; i < ids.size(); i++)
    {
        ids[i] = i;
    }

    DefaultPlanner::init_heuristics(env);
    initialize_extra_weights();
    if (path_planning_method == "build_row_column_highway" && is_warehouse_map())
    {
        build_row_column_highway();
    }
    else if (path_planning_method == "build_bottleneck_lane_highway")
    {
        build_bottleneck_lane_highway();
    }
    else if (path_planning_method == "build_orz_bottlenack_hignway" && is_orz_map())
    {
        build_orz_bottlenack_hignway();
    }
    else if (path_planning_method == "orz_tidal_highway" && is_orz_map())
    {
        build_orz_tidal_highway();
    }
    else if (path_planning_method == "orz_region_idle_parking" && is_orz_map())
    {
        build_orz_region_idle_parking();
    }
    else if (path_planning_method == "room_region_idle_parking" && is_room_map())
    {
        build_room_region_idle_parking();
    }
    else if (path_planning_method == "orz_tidal_priority" && is_orz_map())
    {
        build_orz_planner_region_id();
    }
    mt1.seed(0);
    srand(0);

    new (&trajLNS) DefaultPlanner::TrajLNS(env, DefaultPlanner::global_heuristictable, DefaultPlanner::global_neighbors);
    trajLNS.init_mem();

    std::shuffle(ids.begin(), ids.end(), mt1);
    for (int i = 0; i < ids.size(); i++)
    {
        priorities[ids[i]] = ((double)(ids.size() - i)) / ((double)(ids.size() + 1));
    }
    initial_priorities = priorities;
}

std::tuple<int, int, int> MAPFPlanner::find_longest_zeros(const std::vector<int>& vec)
{
    int max_length = 0;
    int start_index = -1;
    int end_index = -1;
    int current_start = -1;
    int current_length = 0;

    for (int i = 0; i < static_cast<int>(vec.size()); i++)
    {
        if (vec[i] == 0)
        {
            if (current_length == 0)
            {
                current_start = i;
            }
            current_length++;
            if (current_length > max_length)
            {
                max_length = current_length;
                start_index = current_start;
                end_index = i;
            }
        }
        else
        {
            current_length = 0;
        }
    }

    return {max_length, start_index, end_index};
}

bool MAPFPlanner::is_warehouse_map() const
{
    return env != nullptr && env->rows == 140 && env->cols == 500;
}

bool MAPFPlanner::is_orz_map() const
{
    return env != nullptr && env->rows == 656 && env->cols == 1491;
}

bool MAPFPlanner::is_room_map() const
{
    if (env == nullptr || env->rows != 64 || env->cols != 64)
    {
        return false;
    }

    int wall_like_rows = 0;
    int wall_like_cols = 0;
    const int wall_threshold = 56;
    for (int row = 0; row < env->rows; row++)
    {
        int obstacle_count = 0;
        for (int col = 0; col < env->cols; col++)
        {
            if (env->map[row * env->cols + col] != 0)
            {
                obstacle_count++;
            }
        }
        if (obstacle_count >= wall_threshold)
        {
            wall_like_rows++;
        }
    }
    for (int col = 0; col < env->cols; col++)
    {
        int obstacle_count = 0;
        for (int row = 0; row < env->rows; row++)
        {
            if (env->map[row * env->cols + col] != 0)
            {
                obstacle_count++;
            }
        }
        if (obstacle_count >= wall_threshold)
        {
            wall_like_cols++;
        }
    }
    return wall_like_rows >= 3 && wall_like_cols >= 3;
}

bool MAPFPlanner::is_single_lane_bridge_sandbox_map() const
{
    return detect_single_lane_bridge_layout(env).valid;
}

bool MAPFPlanner::uses_extra_weighted_highway() const
{
    return path_planning_method == "build_row_column_highway" ||
           path_planning_method == "build_bottleneck_lane_highway" ||
           path_planning_method == "build_orz_bottlenack_hignway" ||
           path_planning_method == "orz_tidal_highway";
}

void MAPFPlanner::build_orz_planner_region_id()
{
    orz_planner_region_id_ready = false;
    orz_planner_region_id.assign(env->map.size(), -1);

    const int rows = env->rows;
    const int cols = env->cols;
    const int map_size = rows * cols;
    std::vector<char> blocked_by_bottleneck(map_size, 0);
    const auto& bottlenecks = get_orz_planner_bottlenecks();

    for (const auto& box : bottlenecks)
    {
        for (int r = box.min_row; r <= box.max_row; r++)
        {
            for (int c = box.min_col; c <= box.max_col; c++)
            {
                const int loc = r * cols + c;
                if (loc >= 0 && loc < map_size && env->map[loc] == 0)
                {
                    blocked_by_bottleneck[loc] = 1;
                }
            }
        }
    }

    std::vector<int> raw_component(map_size, -1);
    std::vector<std::vector<int>> components;
    std::vector<int> queue;
    queue.reserve(map_size);
    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};

    for (int loc = 0; loc < map_size; loc++)
    {
        if (env->map[loc] != 0 || blocked_by_bottleneck[loc] || raw_component[loc] != -1)
        {
            continue;
        }

        const int component_id = static_cast<int>(components.size());
        components.push_back({});
        queue.clear();
        queue.push_back(loc);
        raw_component[loc] = component_id;

        for (int head = 0; head < static_cast<int>(queue.size()); head++)
        {
            const int cur = queue[head];
            components.back().push_back(cur);
            const int row = cur / cols;
            const int col = cur % cols;
            for (int d = 0; d < 4; d++)
            {
                const int nr = row + dr[d];
                const int nc = col + dc[d];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols)
                {
                    continue;
                }
                const int nxt = nr * cols + nc;
                if (env->map[nxt] != 0 || blocked_by_bottleneck[nxt] || raw_component[nxt] != -1)
                {
                    continue;
                }
                raw_component[nxt] = component_id;
                queue.push_back(nxt);
            }
        }
    }

    std::vector<int> component_order(components.size());
    for (int i = 0; i < static_cast<int>(component_order.size()); i++)
    {
        component_order[i] = i;
    }
    std::sort(component_order.begin(), component_order.end(), [&](int a, int b) {
        return components[a].size() > components[b].size();
    });
    if (component_order.size() > 7)
    {
        component_order.resize(7);
    }

    std::sort(component_order.begin(), component_order.end(), [&](int a, int b) {
        long long sum_a = 0;
        long long sum_b = 0;
        for (int loc : components[a]) sum_a += loc % cols;
        for (int loc : components[b]) sum_b += loc % cols;
        return sum_a * static_cast<long long>(components[b].size()) <
               sum_b * static_cast<long long>(components[a].size());
    });

    for (int region = 0; region < static_cast<int>(component_order.size()); region++)
    {
        const int component_id = component_order[region];
        for (int loc : components[component_id])
        {
            orz_planner_region_id[loc] = region;
        }
    }

    orz_planner_region_id_ready = true;
    std::cout << "orz planner region id built: regions="
              << component_order.size() << std::endl;
}

void MAPFPlanner::build_orz_region_idle_parking()
{
    orz_planner_region_id_ready = false;
    orz_region_idle_parking_ready = false;
    orz_planner_region_id.assign(env->map.size(), -1);
    orz_region_idle_parking_cells.assign(7, {});

    const int rows = env->rows;
    const int cols = env->cols;
    const int map_size = rows * cols;
    std::vector<char> blocked_by_bottleneck(map_size, 0);
    const auto& bottlenecks = get_orz_planner_bottlenecks();

    for (const auto& box : bottlenecks)
    {
        for (int r = box.min_row; r <= box.max_row; r++)
        {
            for (int c = box.min_col; c <= box.max_col; c++)
            {
                const int loc = r * cols + c;
                if (loc >= 0 && loc < map_size && env->map[loc] == 0)
                {
                    blocked_by_bottleneck[loc] = 1;
                }
            }
        }
    }

    std::vector<int> raw_component(map_size, -1);
    std::vector<std::vector<int>> components;
    std::vector<int> queue;
    queue.reserve(map_size);
    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};

    for (int loc = 0; loc < map_size; loc++)
    {
        if (env->map[loc] != 0 || blocked_by_bottleneck[loc] || raw_component[loc] != -1)
        {
            continue;
        }

        const int component_id = static_cast<int>(components.size());
        components.push_back({});
        queue.clear();
        queue.push_back(loc);
        raw_component[loc] = component_id;

        for (int head = 0; head < static_cast<int>(queue.size()); head++)
        {
            const int cur = queue[head];
            components.back().push_back(cur);
            const int row = cur / cols;
            const int col = cur % cols;
            for (int d = 0; d < 4; d++)
            {
                const int nr = row + dr[d];
                const int nc = col + dc[d];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols)
                {
                    continue;
                }
                const int nxt = nr * cols + nc;
                if (env->map[nxt] != 0 || blocked_by_bottleneck[nxt] || raw_component[nxt] != -1)
                {
                    continue;
                }
                raw_component[nxt] = component_id;
                queue.push_back(nxt);
            }
        }
    }

    std::vector<int> component_order(components.size());
    for (int i = 0; i < static_cast<int>(component_order.size()); i++)
    {
        component_order[i] = i;
    }
    std::sort(component_order.begin(), component_order.end(), [&](int a, int b) {
        return components[a].size() > components[b].size();
    });
    if (component_order.size() > 7)
    {
        component_order.resize(7);
    }

    std::sort(component_order.begin(), component_order.end(), [&](int a, int b) {
        long long sum_a = 0;
        long long sum_b = 0;
        for (int loc : components[a]) sum_a += loc % cols;
        for (int loc : components[b]) sum_b += loc % cols;
        return sum_a * static_cast<long long>(components[b].size()) <
               sum_b * static_cast<long long>(components[a].size());
    });

    std::vector<int> component_to_region(components.size(), -1);
    for (int region = 0; region < static_cast<int>(component_order.size()); region++)
    {
        const int component_id = component_order[region];
        component_to_region[component_id] = region;
        for (int loc : components[component_id])
        {
            orz_planner_region_id[loc] = region;
        }
    }

    struct ParkingCandidate
    {
        int loc;
        int score;
    };
    std::vector<std::vector<ParkingCandidate>> candidates(7);

    auto walkable = [&](int row, int col) -> bool
    {
        if (row < 0 || row >= rows || col < 0 || col >= cols)
        {
            return false;
        }
        return env->map[row * cols + col] == 0;
    };

    for (int loc = 0; loc < map_size; loc++)
    {
        const int region = orz_planner_region_id[loc];
        if (region < 0 || region >= 7)
        {
            continue;
        }

        const int row = loc / cols;
        const int col = loc % cols;
        int degree = 0;
        for (int d = 0; d < 4; d++)
        {
            if (walkable(row + dr[d], col + dc[d]))
            {
                degree++;
            }
        }
        if (degree < 3)
        {
            continue;
        }

        int open_count = 0;
        for (int rr = row - 3; rr <= row + 3; rr++)
        {
            for (int cc = col - 3; cc <= col + 3; cc++)
            {
                if (walkable(rr, cc))
                {
                    open_count++;
                }
            }
        }

        int nearest_bottleneck = INT_MAX;
        for (const auto& box : bottlenecks)
        {
            const int br = std::max(box.min_row, std::min(row, box.max_row));
            const int bc = std::max(box.min_col, std::min(col, box.max_col));
            nearest_bottleneck = std::min(nearest_bottleneck, std::abs(row - br) + std::abs(col - bc));
        }

        const int score = open_count * 8 + degree * 40 + std::min(nearest_bottleneck, 128);
        candidates[region].push_back({loc, score});
    }

    for (int region = 0; region < 7; region++)
    {
        auto& region_candidates = candidates[region];
        std::sort(region_candidates.begin(), region_candidates.end(), [](const ParkingCandidate& a, const ParkingCandidate& b) {
            if (a.score != b.score)
            {
                return a.score > b.score;
            }
            return a.loc < b.loc;
        });
        const int keep = std::min(256, static_cast<int>(region_candidates.size()));
        orz_region_idle_parking_cells[region].reserve(keep);
        for (int i = 0; i < keep; i++)
        {
            orz_region_idle_parking_cells[region].push_back(region_candidates[i].loc);
        }
    }

    orz_planner_region_id_ready = true;
    orz_region_idle_parking_ready = true;
    std::cout << "orz region idle parking built:";
    for (int region = 0; region < 7; region++)
    {
        std::cout << " r" << region << "=" << orz_region_idle_parking_cells[region].size();
    }
    std::cout << std::endl;
}

int MAPFPlanner::get_orz_planner_region_id(int loc) const
{
    if (loc < 0 || loc >= static_cast<int>(orz_planner_region_id.size()))
    {
        return -1;
    }
    return orz_planner_region_id[loc];
}

int MAPFPlanner::get_orz_region_idle_parking_goal(int agent_id) const
{
    if (!orz_region_idle_parking_ready ||
        agent_id < 0 ||
        agent_id >= static_cast<int>(env->start_states.size()))
    {
        return env->start_states[agent_id].location;
    }

    const int start_loc = env->start_states[agent_id].location;
    int region = get_orz_planner_region_id(start_loc);
    std::vector<int> fallback_candidates;
    const std::vector<int>* candidates = nullptr;
    if (region >= 0 && region < static_cast<int>(orz_region_idle_parking_cells.size()) &&
        !orz_region_idle_parking_cells[region].empty())
    {
        candidates = &orz_region_idle_parking_cells[region];
    }
    else
    {
        for (const auto& region_cells : orz_region_idle_parking_cells)
        {
            fallback_candidates.insert(fallback_candidates.end(), region_cells.begin(), region_cells.end());
        }
        candidates = &fallback_candidates;
    }

    if (candidates == nullptr || candidates->empty())
    {
        return start_loc;
    }

    const int row = start_loc / env->cols;
    const int col = start_loc % env->cols;
    int best_loc = start_loc;
    int best_score = INT_MAX;
    for (int loc : *candidates)
    {
        const int dist = std::abs(row - loc / env->cols) + std::abs(col - loc % env->cols);
        if (dist < best_score)
        {
            best_score = dist;
            best_loc = loc;
        }
    }
    return best_loc;
}

void MAPFPlanner::build_room_region_idle_parking()
{
    room_planner_region_id_ready = false;
    room_region_idle_parking_ready = false;
    room_planner_region_id.assign(env->map.size(), -1);
    room_region_idle_parking_cells.assign(ROOM_REGION_COUNT, {});

    const int rows = env->rows;
    const int cols = env->cols;
    const int map_size = rows * cols;
    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};

    auto walkable = [&](int row, int col) -> bool
    {
        if (row < 0 || row >= rows || col < 0 || col >= cols)
        {
            return false;
        }
        return env->map[row * cols + col] == 0;
    };

    auto is_partition_wall = [](int coord) -> bool
    {
        return coord > 0 && coord % ROOM_PARTITION_SIZE == 0;
    };

    std::vector<int> door_locs;
    for (int loc = 0; loc < map_size; loc++)
    {
        if (env->map[loc] != 0)
        {
            continue;
        }
        const int row = loc / cols;
        const int col = loc % cols;
        room_planner_region_id[loc] = room_region_id_from_row_col(row, col);
        if (is_partition_wall(row) || is_partition_wall(col))
        {
            door_locs.push_back(loc);
        }
    }

    const std::vector<std::pair<int, int>> crowded_doors = {
        {ROOM_C_DOOR_ROW, ROOM_C_DOOR_COL},
        {ROOM_A_DOOR_ROW, ROOM_A_DOOR_COL},
    };

    struct ParkingCandidate
    {
        int loc;
        int score;
    };
    std::vector<std::vector<ParkingCandidate>> candidates(ROOM_REGION_COUNT);

    for (int loc = 0; loc < map_size; loc++)
    {
        if (env->map[loc] != 0)
        {
            continue;
        }
        const int row = loc / cols;
        const int col = loc % cols;
        const int region = room_planner_region_id[loc];
        if (region < 0 || region >= ROOM_REGION_COUNT)
        {
            continue;
        }

        // Parking inside room interiors only. Door cells and wall-line holes are for traffic, not waiting.
        if (is_partition_wall(row) || is_partition_wall(col))
        {
            continue;
        }

        int degree = 0;
        for (int d = 0; d < 4; d++)
        {
            if (walkable(row + dr[d], col + dc[d]))
            {
                degree++;
            }
        }
        if (degree < 3)
        {
            continue;
        }

        int open_count = 0;
        for (int rr = row - 3; rr <= row + 3; rr++)
        {
            for (int cc = col - 3; cc <= col + 3; cc++)
            {
                if (walkable(rr, cc))
                {
                    open_count++;
                }
            }
        }

        int nearest_door = INT_MAX;
        for (int door_loc : door_locs)
        {
            nearest_door = std::min(nearest_door,
                                    std::abs(row - door_loc / cols) + std::abs(col - door_loc % cols));
        }

        int nearest_crowded_door = INT_MAX;
        for (const auto& door : crowded_doors)
        {
            nearest_crowded_door = std::min(nearest_crowded_door,
                                            std::abs(row - door.first) + std::abs(col - door.second));
        }

        int buffer_penalty = 0;
        if (room_c_vote_buffer_contains(row, col) || room_a_vote_buffer_contains(row, col))
        {
            buffer_penalty += 200;
        }
        if (room_c_top_control_buffer_contains(row, col) || room_c_bottom_control_buffer_contains(row, col) ||
            room_a_left_control_buffer_contains(row, col) ||
            room_a_right_control_buffer_contains(row, col) || room_c_door_contains(row, col) ||
            room_a_door_contains(row, col))
        {
            buffer_penalty += 400;
        }

        const int local_row = row % ROOM_PARTITION_SIZE;
        const int local_col = col % ROOM_PARTITION_SIZE;
        const int dist_to_room_edge = std::min(std::min(local_row, ROOM_PARTITION_SIZE - local_row),
                                               std::min(local_col, ROOM_PARTITION_SIZE - local_col));

        const int score = open_count * 10 +
                          degree * 50 +
                          std::min(nearest_door, 64) * 6 +
                          std::min(nearest_crowded_door, 64) * 10 +
                          dist_to_room_edge * 12 -
                          buffer_penalty;
        candidates[region].push_back({loc, score});
    }

    for (int region = 0; region < ROOM_REGION_COUNT; region++)
    {
        auto& region_candidates = candidates[region];
        std::sort(region_candidates.begin(), region_candidates.end(), [](const ParkingCandidate& a, const ParkingCandidate& b) {
            if (a.score != b.score)
            {
                return a.score > b.score;
            }
            return a.loc < b.loc;
        });
        const int keep = std::min(64, static_cast<int>(region_candidates.size()));
        room_region_idle_parking_cells[region].reserve(keep);
        for (int i = 0; i < keep; i++)
        {
            room_region_idle_parking_cells[region].push_back(region_candidates[i].loc);
        }
    }

    room_planner_region_id_ready = true;
    room_region_idle_parking_ready = true;
    std::cout << "room region idle parking built:";
    for (int region = 0; region < ROOM_REGION_COUNT; region++)
    {
        std::cout << " r" << region << "=" << room_region_idle_parking_cells[region].size();
    }
    std::cout << std::endl;
}

int MAPFPlanner::get_room_planner_region_id(int loc) const
{
    if (loc < 0 || loc >= static_cast<int>(room_planner_region_id.size()))
    {
        return -1;
    }
    return room_planner_region_id[loc];
}

int MAPFPlanner::get_room_region_idle_parking_goal(int agent_id) const
{
    if (!room_region_idle_parking_ready ||
        agent_id < 0 ||
        agent_id >= static_cast<int>(env->start_states.size()))
    {
        return env->start_states[agent_id].location;
    }

    const int start_loc = env->start_states[agent_id].location;
    const int row = start_loc / env->cols;
    const int col = start_loc % env->cols;
    auto is_partition_wall = [](int coord) -> bool
    {
        return coord > 0 && coord % ROOM_PARTITION_SIZE == 0;
    };
    auto walkable = [&](int rr, int cc) -> bool
    {
        return rr >= 0 && rr < env->rows && cc >= 0 && cc < env->cols &&
               env->map[rr * env->cols + cc] == 0;
    };
    auto near_room_door = [&]() -> bool
    {
        for (int rr = row - 4; rr <= row + 4; rr++)
        {
            for (int cc = col - 4; cc <= col + 4; cc++)
            {
                if (std::abs(rr - row) + std::abs(cc - col) > 4)
                {
                    continue;
                }
                if (walkable(rr, cc) && (is_partition_wall(rr) || is_partition_wall(cc)))
                {
                    return true;
                }
            }
        }
        return false;
    };

    const bool should_repark =
        room_c_vote_buffer_contains(row, col) ||
        room_a_vote_buffer_contains(row, col) ||
        near_room_door();
    if (!should_repark)
    {
        return start_loc;
    }

    int region = get_room_planner_region_id(start_loc);
    std::vector<int> fallback_candidates;
    const std::vector<int>* candidates = nullptr;
    if (region >= 0 && region < static_cast<int>(room_region_idle_parking_cells.size()) &&
        !room_region_idle_parking_cells[region].empty())
    {
        candidates = &room_region_idle_parking_cells[region];
    }
    else
    {
        for (const auto& region_cells : room_region_idle_parking_cells)
        {
            fallback_candidates.insert(fallback_candidates.end(), region_cells.begin(), region_cells.end());
        }
        candidates = &fallback_candidates;
    }

    if (candidates == nullptr || candidates->empty())
    {
        return start_loc;
    }

    int best_loc = start_loc;
    int best_score = INT_MAX;
    const int agent_offset = std::max(0, agent_id % 7);
    for (int loc : *candidates)
    {
        const int dist = std::abs(row - loc / env->cols) + std::abs(col - loc % env->cols);
        // Small deterministic spread so many idle agents in the same room do not all choose one cell.
        const int spread = std::abs((loc % 7) - agent_offset);
        const int score = dist * 10 + spread;
        if (score < best_score)
        {
            best_score = score;
            best_loc = loc;
        }
    }
    return best_loc;
}

int MAPFPlanner::get_orz_tidal_priority_area(int loc) const
{
    if (env == nullptr || loc < 0 || loc >= static_cast<int>(env->map.size()))
    {
        return -1;
    }

    const int cols = env->cols;
    const auto& bottlenecks = get_orz_planner_bottlenecks();
    for (int i = 0; i < static_cast<int>(bottlenecks.size()); i++)
    {
        if (loc_in_orz_planner_box(loc, cols, bottlenecks[i]))
        {
            return 100 + i;
        }
    }

    return get_orz_planner_region_id(loc);
}

int MAPFPlanner::get_orz_tidal_priority_chain_index(int area) const
{
    switch (area)
    {
    case 0: return 0;    // R0
    case 102: return 1;  // B3
    case 1: return 2;    // R1
    case 104: return 3;  // B5
    case 3: return 4;    // R3
    case 100: return 5;  // B1
    case 2: return 6;    // R2
    case 101: return 7;  // B2
    case 4: return 8;    // R4
    case 103: return 9;  // B4
    case 5: return 10;   // R5
    case 105: return 11; // B6
    case 6: return 12;   // R6
    default: return -1;
    }
}

void MAPFPlanner::apply_orz_tidal_priority(std::vector<double>& pibt_priority)
{
    if (path_planning_method != "orz_tidal_priority" ||
        env == nullptr ||
        !is_orz_map() ||
        pibt_priority.size() < static_cast<size_t>(env->num_of_agents))
    {
        return;
    }

    if (!orz_planner_region_id_ready)
    {
        build_orz_planner_region_id();
    }

    const int period = std::max(2, orz_tidal_priority_period);
    const int half_period = std::max(1, period / 2);
    const int timestep = env->system_timestep >= 0 ? env->system_timestep : env->curr_timestep;
    const int phase = timestep % period;
    const bool prefer_right_flow = phase < half_period;

    int boosted = 0;
    int penalized = 0;
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (env->goal_locations[agent].empty())
        {
            continue;
        }

        const int curr_area = get_orz_tidal_priority_area(env->start_states[agent].location);
        const int goal_area = get_orz_tidal_priority_area(env->goal_locations[agent].front().first);
        const int curr_chain = get_orz_tidal_priority_chain_index(curr_area);
        const int goal_chain = get_orz_tidal_priority_chain_index(goal_area);
        if (curr_chain < 0 || goal_chain < 0 || curr_chain == goal_chain)
        {
            continue;
        }

        const bool is_right_flow = goal_chain > curr_chain;
        const bool preferred = is_right_flow == prefer_right_flow;
        pibt_priority[agent] += preferred ? orz_tidal_priority_delta : -orz_tidal_priority_delta;
        if (preferred) boosted++;
        else penalized++;
    }

    if (timestep % half_period == 0 && last_orz_tidal_priority_log_timestep != timestep)
    {
        last_orz_tidal_priority_log_timestep = timestep;
        std::cout << "orz tidal priority phase: "
                  << (prefer_right_flow ? "right-flow" : "left-flow")
                  << " timestep=" << timestep
                  << " boosted=" << boosted
                  << " penalized=" << penalized
                  << " delta=" << orz_tidal_priority_delta << std::endl;
    }
}

void MAPFPlanner::initialize_extra_weights()
{
    if (env == nullptr)
    {
        return;
    }
    extra_weights.assign(env->rows * env->cols, std::vector<int>(4, 0));
}

void MAPFPlanner::build_row_column_highway()
{
    if (env == nullptr || env->rows <= 2 || env->cols <= 2)
    {
        return;
    }
    if (extra_weights.size() != static_cast<size_t>(env->rows * env->cols))
    {
        initialize_extra_weights();
    }

    grid.assign(env->rows, std::vector<int>(env->cols, 1));
    for (int row = 0; row < env->rows; row++)
    {
        for (int col = 0; col < env->cols; col++)
        {
            int loc = row * env->cols + col;
            grid[row][col] = env->map[loc];
        }
    }

    std::vector<int> rows_longest_zeros(env->rows, 0);
    for (int row = 0; row < env->rows; row++)
    {
        auto [max_length, start_index, end_index] = find_longest_zeros(grid[row]);
        (void)start_index;
        (void)end_index;
        rows_longest_zeros[row] = max_length;
    }

    std::vector<int> passage_rows;
    for (int row = 1; row < env->rows - 1; row++)
    {
        if (rows_longest_zeros[row] > env->cols / 2 &&
            rows_longest_zeros[row - 1] < env->cols / 2 &&
            rows_longest_zeros[row + 1] < env->cols / 2)
        {
            passage_rows.emplace_back(row);
        }
    }

    for (int i = 0; i < static_cast<int>(passage_rows.size()); i++)
    {
        int row = passage_rows[i];
        for (int col = 1; col < env->cols - 1; col++)
        {
            int loc = row * env->cols + col;
            if (i % 2 == 0)
            {
                extra_weights[loc][2] = MAX_TIMESTEP;
            }
            else
            {
                extra_weights[loc][0] = MAX_TIMESTEP;
            }
        }
    }

    std::vector<int> columns_longest_zeros(env->cols, 0);
    for (int col = 0; col < env->cols; col++)
    {
        std::vector<int> each_column(env->rows, 1);
        for (int row = 0; row < env->rows; row++)
        {
            each_column[row] = grid[row][col];
        }
        auto [max_length, start_index, end_index] = find_longest_zeros(each_column);
        (void)start_index;
        (void)end_index;
        columns_longest_zeros[col] = max_length;
    }

    std::vector<int> passage_columns;
    for (int col = 1; col < env->cols - 1; col++)
    {
        if (columns_longest_zeros[col] > env->rows / 2 &&
            columns_longest_zeros[col - 1] < env->rows / 2 &&
            columns_longest_zeros[col + 1] < env->rows / 2)
        {
            passage_columns.emplace_back(col);
        }
    }

    for (int i = 0; i < static_cast<int>(passage_columns.size()); i++)
    {
        int col = passage_columns[i];
        for (int row = 1; row < env->rows - 1; row++)
        {
            int loc = row * env->cols + col;
            if (i % 2 == 0)
            {
                extra_weights[loc][3] = MAX_TIMESTEP;
            }
            else
            {
                extra_weights[loc][1] = MAX_TIMESTEP;
            }
        }
    }

    std::cout << "MAPFPlanner row-column highway enabled: rows="
              << passage_rows.size() << ", columns=" << passage_columns.size() << std::endl;
}

void MAPFPlanner::build_bottleneck_lane_highway()
{
    if (env == nullptr || env->rows <= 2 || env->cols <= 2)
    {
        return;
    }
    if (extra_weights.size() != static_cast<size_t>(env->rows * env->cols))
    {
        initialize_extra_weights();
    }

    const int rows = env->rows;
    const int cols = env->cols;
    const int map_size = rows * cols;
    const int min_component_size = 8;
    const int min_major_span = 6;
    const double axis_ratio = 2.25;

    auto is_walkable = [&](int row, int col) -> bool {
        if (row < 0 || row >= rows || col < 0 || col >= cols)
        {
            return false;
        }
        return env->map[row * cols + col] == 0;
    };

    auto degree = [&](int row, int col) -> int {
        int deg = 0;
        deg += is_walkable(row, col + 1) ? 1 : 0;
        deg += is_walkable(row + 1, col) ? 1 : 0;
        deg += is_walkable(row, col - 1) ? 1 : 0;
        deg += is_walkable(row - 1, col) ? 1 : 0;
        return deg;
    };

    auto add_penalty = [&](int loc, int dir) {
        if (loc < 0 || loc >= map_size || dir < 0 || dir >= 4)
        {
            return;
        }
        extra_weights[loc][dir] = std::max(extra_weights[loc][dir], MAX_TIMESTEP);
    };

    auto penalize_opposite = [&](int loc, double dx, double dy) {
        const double eps = 0.35;
        if (dx > eps)
        {
            add_penalty(loc, 2); // prefer east, penalize west
        }
        else if (dx < -eps)
        {
            add_penalty(loc, 0); // prefer west, penalize east
        }
        if (dy > eps)
        {
            add_penalty(loc, 3); // prefer south, penalize north
        }
        else if (dy < -eps)
        {
            add_penalty(loc, 1); // prefer north, penalize south
        }
    };

    std::vector<unsigned char> corridor(map_size, 0);
    for (int row = 0; row < rows; row++)
    {
        for (int col = 0; col < cols; col++)
        {
            if (is_walkable(row, col) && degree(row, col) <= 2)
            {
                corridor[row * cols + col] = 1;
            }
        }
    }

    std::vector<unsigned char> visited(map_size, 0);
    std::vector<int> component;
    std::queue<int> open;
    int weighted_components = 0;
    int weighted_cells = 0;

    for (int start = 0; start < map_size; start++)
    {
        if (!corridor[start] || visited[start])
        {
            continue;
        }

        component.clear();
        visited[start] = 1;
        open.push(start);

        int min_row = rows;
        int max_row = -1;
        int min_col = cols;
        int max_col = -1;
        double sum_row = 0.0;
        double sum_col = 0.0;

        while (!open.empty())
        {
            int loc = open.front();
            open.pop();
            component.push_back(loc);

            int row = loc / cols;
            int col = loc % cols;
            min_row = std::min(min_row, row);
            max_row = std::max(max_row, row);
            min_col = std::min(min_col, col);
            max_col = std::max(max_col, col);
            sum_row += row;
            sum_col += col;

            const int neighbors[4] = {loc + 1, loc + cols, loc - 1, loc - cols};
            for (int next : neighbors)
            {
                if (next < 0 || next >= map_size || visited[next] || !corridor[next])
                {
                    continue;
                }
                if (!DefaultPlanner::validateMove(loc, next, env))
                {
                    continue;
                }
                visited[next] = 1;
                open.push(next);
            }
        }

        int comp_size = static_cast<int>(component.size());
        int span_row = max_row - min_row + 1;
        int span_col = max_col - min_col + 1;
        int major_span = std::max(span_row, span_col);
        int minor_span = std::min(span_row, span_col);
        if (comp_size < min_component_size || major_span < min_major_span || minor_span < 2)
        {
            continue;
        }

        double mean_row = sum_row / comp_size;
        double mean_col = sum_col / comp_size;
        double var_row = 0.0;
        double var_col = 0.0;
        double cov = 0.0;
        for (int loc : component)
        {
            double row_delta = (loc / cols) - mean_row;
            double col_delta = (loc % cols) - mean_col;
            var_row += row_delta * row_delta;
            var_col += col_delta * col_delta;
            cov += row_delta * col_delta;
        }

        double dx = 1.0;
        double dy = 0.0;
        if (span_col > span_row * axis_ratio)
        {
            dx = 1.0;
            dy = 0.0;
        }
        else if (span_row > span_col * axis_ratio)
        {
            dx = 0.0;
            dy = 1.0;
        }
        else
        {
            double trace = var_col + var_row;
            double diff = var_col - var_row;
            double root = std::sqrt(diff * diff + 4.0 * cov * cov);
            double lambda = (trace + root) / 2.0;
            dx = cov;
            dy = lambda - var_col;
            if (std::abs(dx) + std::abs(dy) < 1e-9)
            {
                dx = span_col >= span_row ? 1.0 : 0.0;
                dy = span_col >= span_row ? 0.0 : 1.0;
            }
            double norm = std::sqrt(dx * dx + dy * dy);
            dx /= norm;
            dy /= norm;
            if ((std::abs(dx) >= std::abs(dy) && dx < 0.0) ||
                (std::abs(dx) < std::abs(dy) && dy < 0.0))
            {
                dx = -dx;
                dy = -dy;
            }
        }

        for (int loc : component)
        {
            double row_delta = (loc / cols) - mean_row;
            double col_delta = (loc % cols) - mean_col;
            double lane_side;
            if (std::abs(dx) > 0.9 && std::abs(dy) < 0.2)
            {
                lane_side = row_delta; // upper lane goes west, lower lane goes east
                if (lane_side < 0.0)
                {
                    penalize_opposite(loc, -1.0, 0.0);
                }
                else
                {
                    penalize_opposite(loc, 1.0, 0.0);
                }
            }
            else if (std::abs(dy) > 0.9 && std::abs(dx) < 0.2)
            {
                lane_side = col_delta; // left lane goes north, right lane goes south
                if (lane_side < 0.0)
                {
                    penalize_opposite(loc, 0.0, -1.0);
                }
                else
                {
                    penalize_opposite(loc, 0.0, 1.0);
                }
            }
            else
            {
                lane_side = col_delta * (-dy) + row_delta * dx;
                if (lane_side < 0.0)
                {
                    penalize_opposite(loc, -dx, -dy);
                }
                else
                {
                    penalize_opposite(loc, dx, dy);
                }
            }
        }

        weighted_components++;
        weighted_cells += comp_size;
    }

    std::cout << "MAPFPlanner bottleneck lane highway enabled: components="
              << weighted_components << ", cells=" << weighted_cells << std::endl;
}

void MAPFPlanner::build_orz_bottlenack_hignway()
{
    initialize_extra_weights();

    if (env == nullptr || !is_orz_map())
    {
        std::cout << "MAPFPlanner bottleneck highway skipped: map is not orz-like" << std::endl;
        return;
    }

    const int rows = env->rows;
    const int cols = env->cols;
    const int map_size = rows * cols;
    const int delta[4] = {1, cols, -1, -cols};
    const double dir_col[4] = {1.0, 0.0, -1.0, 0.0};
    const double dir_row[4] = {0.0, 1.0, 0.0, -1.0};

    auto in_box = [&](int row, int col, const OrzPlannerBox& box) -> bool {
        return row >= box.min_row && row <= box.max_row &&
               col >= box.min_col && col <= box.max_col;
    };

    auto is_walkable = [&](int loc) -> bool {
        return loc >= 0 && loc < map_size && env->map[loc] == 0;
    };

    auto valid_box_move = [&](int from, int to, const OrzPlannerBox& box) -> bool {
        if (!is_walkable(to))
        {
            return false;
        }
        const int row = to / cols;
        const int col = to % cols;
        return in_box(row, col, box) && DefaultPlanner::validateMove(from, to, env);
    };

    int built_lines = 0;
    int weighted_cells = 0;
    int centerline_cells = 0;

    for (const OrzPlannerBox& raw_box : get_orz_planner_bottlenecks())
    {
        OrzPlannerBox box{
            std::max(0, raw_box.min_row),
            std::min(rows - 1, raw_box.max_row),
            std::max(0, raw_box.min_col),
            std::min(cols - 1, raw_box.max_col),
        };

        std::vector<int> cells;
        std::vector<int> perimeter_cells;
        std::vector<int> wall_dist(map_size, -1);
        std::queue<int> open;

        for (int row = box.min_row; row <= box.max_row; row++)
        {
            for (int col = box.min_col; col <= box.max_col; col++)
            {
                const int loc = row * cols + col;
                if (!is_walkable(loc))
                {
                    continue;
                }

                cells.push_back(loc);
                if (row == box.min_row || row == box.max_row || col == box.min_col || col == box.max_col)
                {
                    perimeter_cells.push_back(loc);
                }

                bool near_wall = false;
                for (int dir = 0; dir < 4; dir++)
                {
                    const int next = loc + delta[dir];
                    const int nr = next / cols;
                    const int nc = next % cols;
                    if (next < 0 || next >= map_size || !in_box(nr, nc, box) || !is_walkable(next) ||
                        !DefaultPlanner::validateMove(loc, next, env))
                    {
                        near_wall = true;
                        break;
                    }
                }

                if (near_wall)
                {
                    wall_dist[loc] = 1;
                    open.push(loc);
                }
            }
        }

        if (cells.size() < 4 || perimeter_cells.size() < 2)
        {
            continue;
        }

        int max_wall_dist = 1;
        while (!open.empty())
        {
            const int loc = open.front();
            open.pop();
            max_wall_dist = std::max(max_wall_dist, wall_dist[loc]);
            for (int dir = 0; dir < 4; dir++)
            {
                const int next = loc + delta[dir];
                if (!valid_box_move(loc, next, box) || wall_dist[next] != -1)
                {
                    continue;
                }
                wall_dist[next] = wall_dist[loc] + 1;
                open.push(next);
            }
        }

        auto farthest_perimeter_from = [&](int source) -> int {
            std::vector<int> dist(map_size, -1);
            std::queue<int> q;
            dist[source] = 0;
            q.push(source);
            while (!q.empty())
            {
                const int loc = q.front();
                q.pop();
                for (int dir = 0; dir < 4; dir++)
                {
                    const int next = loc + delta[dir];
                    if (!valid_box_move(loc, next, box) || dist[next] != -1)
                    {
                        continue;
                    }
                    dist[next] = dist[loc] + 1;
                    q.push(next);
                }
            }

            int best = source;
            int best_dist = -1;
            for (int loc : perimeter_cells)
            {
                if (dist[loc] > best_dist)
                {
                    best_dist = dist[loc];
                    best = loc;
                }
            }
            return best;
        };

        const int endpoint_a = farthest_perimeter_from(perimeter_cells.front());
        const int endpoint_b = farthest_perimeter_from(endpoint_a);
        if (endpoint_a == endpoint_b)
        {
            continue;
        }

        const int inf = std::numeric_limits<int>::max() / 4;
        std::vector<int> dijkstra_dist(map_size, inf);
        std::vector<int> parent(map_size, -1);
        using Node = std::pair<int, int>;
        std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
        dijkstra_dist[endpoint_a] = 0;
        pq.push({0, endpoint_a});

        while (!pq.empty())
        {
            auto [dist, loc] = pq.top();
            pq.pop();
            if (dist != dijkstra_dist[loc])
            {
                continue;
            }
            if (loc == endpoint_b)
            {
                break;
            }
            for (int dir = 0; dir < 4; dir++)
            {
                const int next = loc + delta[dir];
                if (!valid_box_move(loc, next, box) || wall_dist[next] < 0)
                {
                    continue;
                }
                const int center_bonus_cost = 4 * (max_wall_dist - wall_dist[next]);
                const int nd = dist + 1 + center_bonus_cost;
                if (nd < dijkstra_dist[next])
                {
                    dijkstra_dist[next] = nd;
                    parent[next] = loc;
                    pq.push({nd, next});
                }
            }
        }

        if (parent[endpoint_b] == -1)
        {
            continue;
        }

        std::vector<int> centerline;
        for (int loc = endpoint_b; loc != -1; loc = parent[loc])
        {
            centerline.push_back(loc);
            if (loc == endpoint_a)
            {
                break;
            }
        }
        std::reverse(centerline.begin(), centerline.end());
        if (centerline.size() < 2)
        {
            continue;
        }

        for (int loc : cells)
        {
            int best_index = 0;
            int best_sq = std::numeric_limits<int>::max();
            const int row = loc / cols;
            const int col = loc % cols;
            for (int i = 0; i < static_cast<int>(centerline.size()); i++)
            {
                const int cr = centerline[i] / cols;
                const int cc = centerline[i] % cols;
                const int dr = row - cr;
                const int dc = col - cc;
                const int sq = dr * dr + dc * dc;
                if (sq < best_sq)
                {
                    best_sq = sq;
                    best_index = i;
                }
            }

            const int prev_index = std::max(0, best_index - 1);
            const int next_index = std::min(static_cast<int>(centerline.size()) - 1, best_index + 1);
            const double tangent_col = static_cast<double>(centerline[next_index] % cols - centerline[prev_index] % cols);
            const double tangent_row = static_cast<double>(centerline[next_index] / cols - centerline[prev_index] / cols);
            const double norm = std::sqrt(tangent_col * tangent_col + tangent_row * tangent_row);
            if (norm < 1e-9)
            {
                continue;
            }

            const double unit_col = tangent_col / norm;
            const double unit_row = tangent_row / norm;
            const double rel_col = static_cast<double>(col - centerline[best_index] % cols);
            const double rel_row = static_cast<double>(row - centerline[best_index] / cols);
            const double side = unit_col * rel_row - unit_row * rel_col;
            if (std::abs(side) < 0.5)
            {
                continue;
            }

            const int lane_sign = side < 0.0 ? 1 : -1;
            for (int dir = 0; dir < 4; dir++)
            {
                const double dot = unit_col * dir_col[dir] + unit_row * dir_row[dir];
                if (lane_sign * dot < -0.35)
                {
                    extra_weights[loc][dir] = std::max(extra_weights[loc][dir], bottleneck_highway_penalty);
                }
            }
            weighted_cells++;
        }

        built_lines++;
        centerline_cells += static_cast<int>(centerline.size());
    }

    std::cout << "MAPFPlanner bottleneck highway enabled: bottlenecks=" << built_lines
              << ", centerline_cells=" << centerline_cells
              << ", weighted_cells=" << weighted_cells
              << ", penalty=" << bottleneck_highway_penalty << std::endl;
}

void MAPFPlanner::build_orz_tidal_highway()
{
    tidal_bottlenecks.clear();
    initialize_extra_weights();

    if (env == nullptr || !is_orz_map())
    {
        std::cout << "MAPFPlanner orz tidal highway skipped: map is not orz-like" << std::endl;
        return;
    }

    struct Box
    {
        int min_row;
        int max_row;
        int min_col;
        int max_col;
    };

    // These boxes come from the observed final-density and whole-run wait hot spots
    // on orz900d. The direction is still computed from walkable cells in each box.
    const std::vector<Box> boxes = {
        {192, 223, 672, 735},
        {96, 127, 736, 767},
        {416, 447, 576, 607},
        {544, 575, 960, 1023},
        {480, 511, 608, 639},
        {480, 511, 1088, 1119},
    };

    const int map_size = env->rows * env->cols;
    for (const Box& box : boxes)
    {
        TidalBottleneck bottleneck;
        bottleneck.min_row = std::max(0, box.min_row);
        bottleneck.max_row = std::min(env->rows - 1, box.max_row);
        bottleneck.min_col = std::max(0, box.min_col);
        bottleneck.max_col = std::min(env->cols - 1, box.max_col);

        double sum_row = 0.0;
        double sum_col = 0.0;
        for (int row = bottleneck.min_row; row <= bottleneck.max_row; row++)
        {
            for (int col = bottleneck.min_col; col <= bottleneck.max_col; col++)
            {
                int loc = row * env->cols + col;
                if (loc < 0 || loc >= map_size || env->map[loc] != 0)
                {
                    continue;
                }
                bottleneck.cells.push_back(loc);
                sum_row += row;
                sum_col += col;
            }
        }

        if (bottleneck.cells.size() < 4)
        {
            continue;
        }

        bottleneck.mean_row = sum_row / static_cast<double>(bottleneck.cells.size());
        bottleneck.mean_col = sum_col / static_cast<double>(bottleneck.cells.size());

        double var_row = 0.0;
        double var_col = 0.0;
        double cov = 0.0;
        for (int loc : bottleneck.cells)
        {
            double row_delta = (loc / env->cols) - bottleneck.mean_row;
            double col_delta = (loc % env->cols) - bottleneck.mean_col;
            var_row += row_delta * row_delta;
            var_col += col_delta * col_delta;
            cov += row_delta * col_delta;
        }

        const double trace = var_col + var_row;
        const double diff = var_col - var_row;
        const double root = std::sqrt(diff * diff + 4.0 * cov * cov);
        const double lambda = (trace + root) / 2.0;
        double dir_col = cov;
        double dir_row = lambda - var_col;
        if (std::abs(dir_col) + std::abs(dir_row) < 1e-9)
        {
            dir_col = (bottleneck.max_col - bottleneck.min_col) >= (bottleneck.max_row - bottleneck.min_row) ? 1.0 : 0.0;
            dir_row = dir_col == 1.0 ? 0.0 : 1.0;
        }
        const double norm = std::sqrt(dir_col * dir_col + dir_row * dir_row);
        bottleneck.dir_col = dir_col / norm;
        bottleneck.dir_row = dir_row / norm;
        if ((std::abs(bottleneck.dir_col) >= std::abs(bottleneck.dir_row) && bottleneck.dir_col < 0.0) ||
            (std::abs(bottleneck.dir_col) < std::abs(bottleneck.dir_row) && bottleneck.dir_row < 0.0))
        {
            bottleneck.dir_col = -bottleneck.dir_col;
            bottleneck.dir_row = -bottleneck.dir_row;
        }

        bottleneck.phase_start_timestep = env->curr_timestep;
        tidal_bottlenecks.push_back(std::move(bottleneck));
    }

    for (const TidalBottleneck& bottleneck : tidal_bottlenecks)
    {
        apply_tidal_bottleneck_weight(bottleneck);
    }
    std::cout << "MAPFPlanner orz tidal highway enabled: bottlenecks="
              << tidal_bottlenecks.size() << ", penalty=" << tidal_highway_penalty << std::endl;
}

void MAPFPlanner::apply_tidal_bottleneck_weight(const TidalBottleneck& bottleneck)
{
    const int delta[4] = {1, env->cols, -1, -env->cols};
    const double dir_dot[4] = {
        bottleneck.dir_col,
        bottleneck.dir_row,
        -bottleneck.dir_col,
        -bottleneck.dir_row,
    };

    for (int loc : bottleneck.cells)
    {
        if (loc < 0 || loc >= static_cast<int>(extra_weights.size()))
        {
            continue;
        }
        for (int dir = 0; dir < 4; dir++)
        {
            if (bottleneck.active_sign * dir_dot[dir] < -0.35)
            {
                extra_weights[loc][dir] = std::max(extra_weights[loc][dir], tidal_highway_penalty);
                const int prev = loc - delta[dir];
                if (prev >= 0 && prev < static_cast<int>(extra_weights.size()) &&
                    DefaultPlanner::validateMove(prev, loc, env))
                {
                    extra_weights[prev][dir] = std::max(extra_weights[prev][dir], tidal_highway_penalty);
                }
            }
        }
    }
}

void MAPFPlanner::update_orz_tidal_highway()
{
    if (env == nullptr || tidal_bottlenecks.empty())
    {
        return;
    }

    initialize_extra_weights();

    const bool can_read_agent_goals =
        env->goal_locations.size() >= static_cast<size_t>(env->num_of_agents) &&
        env->curr_states.size() >= static_cast<size_t>(env->num_of_agents);

    for (TidalBottleneck& bottleneck : tidal_bottlenecks)
    {
        int demand_pos = 0;
        int demand_neg = 0;
        if (can_read_agent_goals)
        {
            for (int agent = 0; agent < env->num_of_agents; agent++)
            {
                if (env->goal_locations[agent].empty())
                {
                    continue;
                }

                const int curr_loc = env->curr_states[agent].location;
                const int goal_loc = env->goal_locations[agent].front().first;
                if (curr_loc < 0 || goal_loc < 0)
                {
                    continue;
                }

                const double curr_side =
                    ((curr_loc % env->cols) - bottleneck.mean_col) * bottleneck.dir_col +
                    ((curr_loc / env->cols) - bottleneck.mean_row) * bottleneck.dir_row;
                const double goal_side =
                    ((goal_loc % env->cols) - bottleneck.mean_col) * bottleneck.dir_col +
                    ((goal_loc / env->cols) - bottleneck.mean_row) * bottleneck.dir_row;

                if (curr_side < -3.0 && goal_side > 3.0)
                {
                    demand_pos++;
                }
                else if (curr_side > 3.0 && goal_side < -3.0)
                {
                    demand_neg++;
                }
            }
        }

        const int elapsed = env->curr_timestep - bottleneck.phase_start_timestep;
        const int active_demand = bottleneck.active_sign > 0 ? demand_pos : demand_neg;
        const int reverse_demand = bottleneck.active_sign > 0 ? demand_neg : demand_pos;
        bool should_switch = false;
        if (can_read_agent_goals)
        {
            if (elapsed >= tidal_max_phase_steps && reverse_demand > 0)
            {
                should_switch = true;
            }
            else if (elapsed >= tidal_min_phase_steps &&
                     reverse_demand > active_demand * 1.2 + 5)
            {
                should_switch = true;
            }
            else if (elapsed == 0 && demand_neg > demand_pos)
            {
                should_switch = true;
            }
        }

        if (should_switch)
        {
            bottleneck.active_sign *= -1;
            bottleneck.phase_start_timestep = env->curr_timestep;
        }

        apply_tidal_bottleneck_weight(bottleneck);
    }
}

/**
 * Plans a path using the default planner implementation.
 *
 * @param time_limit The time limit allocated for planning (in milliseconds).
 * @param plan The plan object whose actions vector will be populated.
 */
void MAPFPlanner::plan(int time_limit, Plan& plan)
{
    int limit = time_limit
        - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count()
        - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    int min_plan_steps = (int)(env->min_planner_communication_time / (env->action_time * env->max_counter)) + 1;

    if (path_planning_method == "default_planner")
    {
        DefaultPlanner::plan(limit, plan.actions, env, min_plan_steps);
        return;
    }

    if (path_planning_method == "orz_tidal_highway")
    {
        update_orz_tidal_highway();
    }

    if (path_planning_method == "pure_pibt")
    {
        pure_pibt_plan(limit, plan.actions, min_plan_steps);
        return;
    }

    if (path_planning_method == "single_lane_left_priority")
    {
        single_lane_left_priority_plan(limit, plan.actions, min_plan_steps);
        return;
    }

    if (path_planning_method == "room_door_left_priority")
    {
        room_door_left_priority_plan(limit, plan.actions, min_plan_steps);
        return;
    }

    if (path_planning_method == "room_door_down_priority")
    {
        room_door_down_priority_plan(limit, plan.actions, min_plan_steps);
        return;
    }

    if (path_planning_method == "room_c_tfo_periodic_vote_tidal_priority" ||
        path_planning_method == "room_c_tfo_down_priority" ||
        path_planning_method == "room_c_tfo_fixed_tidal_priority")
    {
        room_c_tfo_periodic_vote_tidal_priority_plan(limit, plan.actions, min_plan_steps);
        return;
    }

    if (path_planning_method == "room_c_pure_pibt_down_priority")
    {
        room_c_pure_pibt_down_priority_plan(limit, plan.actions, min_plan_steps);
        return;
    }

    if (path_planning_method == "kei18_lacam0_config_search")
    {
        kei18_lacam0_config_search_plan(limit, plan.actions, min_plan_steps);
        return;
    }

    my_plan(limit, plan.actions, min_plan_steps);
}

State MAPFPlanner::rollout_next_state_for_my_plan(const State& state, Action action) const
{
    State next = state;
    next.timestep = state.timestep + 1;

    if (action == Action::CR)
    {
        next.orientation = (state.orientation + 1) % 4;
        return next;
    }
    if (action == Action::CCR)
    {
        next.orientation = (state.orientation + 3) % 4;
        return next;
    }
    if (action != Action::FW)
    {
        return next;
    }

    int delta = 0;
    if (state.orientation == 0) delta = 1;
    if (state.orientation == 1) delta = env->cols;
    if (state.orientation == 2) delta = -1;
    if (state.orientation == 3) delta = -env->cols;

    int next_loc = state.location + delta;
    if (next_loc >= 0 && next_loc < env->map.size() && DefaultPlanner::validateMove(state.location, next_loc, env))
    {
        next.location = next_loc;
    }
    return next;
}

void MAPFPlanner::initialize_dummy_goals_if_needed_for_my_plan()
{
    if (env->curr_timestep != 0)
        return;
    dummy_goals.resize(env->num_of_agents);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        dummy_goals.at(i) = env->start_states.at(i).location;
    }
}

void MAPFPlanner::setup_multistep_episode_state_for_my_plan(TimePoint flow_end_time,
                                                            std::vector<double>& local_priority)
{
    prev_decision.clear();
    prev_decision.resize(env->map.size(), -1);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (std::chrono::steady_clock::now() < flow_end_time)
        {
            for (int j = 0; j < env->goal_locations[i].size(); j++)
            {
                int goal_loc = env->goal_locations[i][j].first;
                if (trajLNS.heuristics.find(goal_loc) == trajLNS.heuristics.end() ||
                    trajLNS.heuristics[goal_loc].empty())
                {
                    DefaultPlanner::init_heuristic(trajLNS.heuristics[goal_loc], env, goal_loc);
                }
            }
        }

        if (env->goal_locations[i].empty())
        {
            if (path_planning_method == "orz_region_idle_parking")
            {
                trajLNS.tasks[i] = get_orz_region_idle_parking_goal(i);
            }
            else if (path_planning_method == "room_region_idle_parking")
            {
                trajLNS.tasks[i] = get_room_region_idle_parking_goal(i);
            }
            else
            {
                trajLNS.tasks[i] = dummy_goals.at(i);
            }
            local_priority[i] = initial_priorities[i];
        }
        else
        {
            trajLNS.tasks[i] = env->goal_locations[i].front().first;
        }

        require_guide_path[i] = false;
        if (trajLNS.trajs[i].empty() || trajLNS.trajs[i].back() != trajLNS.tasks[i])
            require_guide_path[i] = true;

        assert(env->start_states[i].location >= 0);
        prev_states[i] = env->start_states[i];
        next_states[i] = State();
        prev_decision[env->start_states[i].location] = i;
        if (decided[i].loc == -1)
        {
            decided[i].loc = env->start_states[i].location;
            assert(decided[i].state == DefaultPlanner::DONE::DONE);
        }
        if (prev_states[i].location == decided[i].loc)
        {
            decided[i].state = DefaultPlanner::DONE::DONE;
        }
        if (decided[i].state == DefaultPlanner::DONE::NOT_DONE)
        {
            decision.at(decided[i].loc) = i;
            next_states[i] = State(decided[i].loc, -1, -1);
        }

        if (require_guide_path[i])
            local_priority[i] = initial_priorities[i];
        else if (!env->goal_locations[i].empty())
            local_priority[i] = local_priority[i] + 1;

        if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1)
        {
            local_priority[i] = local_priority[i] + 10;
        }
    }
}

void MAPFPlanner::update_guide_paths_once_for_my_plan(TimePoint flow_end_time)
{
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (std::chrono::steady_clock::now() > flow_end_time)
            break;
        if (require_guide_path[i])
        {
            std::vector<int> old_traj = trajLNS.trajs[i];
            if (!trajLNS.trajs[i].empty())
                DefaultPlanner::remove_traj(trajLNS, i);
            bool updated = uses_extra_weighted_highway()
                ? HighwayPlanner::update_traj(trajLNS, extra_weights, i, &flow_end_time)
                : DefaultPlanner::update_traj(trajLNS, i, &flow_end_time);
            if (!updated)
            {
                trajLNS.trajs[i] = old_traj;
                if (!old_traj.empty())
                {
                    DefaultPlanner::add_traj(trajLNS, i);
                }
                break;
            }
        }
    }

    std::unordered_set<int> updated;
    if (uses_extra_weighted_highway())
    {
        HighwayPlanner::frank_wolfe(trajLNS, extra_weights, updated, flow_end_time);
    }
    else
    {
        DefaultPlanner::frank_wolfe(trajLNS, updated, flow_end_time);
    }
}

void MAPFPlanner::refresh_multistep_step_state_for_my_plan(std::vector<double>& local_priority)
{
    prev_decision.clear();
    prev_decision.resize(env->map.size(), -1);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (env->goal_locations[i].empty())
        {
            if (path_planning_method == "orz_region_idle_parking")
            {
                trajLNS.tasks[i] = get_orz_region_idle_parking_goal(i);
            }
            else if (path_planning_method == "room_region_idle_parking")
            {
                trajLNS.tasks[i] = get_room_region_idle_parking_goal(i);
            }
            else
            {
                trajLNS.tasks[i] = dummy_goals.at(i);
            }
            local_priority[i] = initial_priorities[i];
        }
        else
        {
            trajLNS.tasks[i] = env->goal_locations[i].front().first;
            local_priority[i] = local_priority[i] + 1;
        }

        assert(env->start_states[i].location >= 0);
        prev_states[i] = env->start_states[i];
        next_states[i] = State();
        prev_decision[env->start_states[i].location] = i;

        if (prev_states[i].location == decided[i].loc)
        {
            decided[i].state = DefaultPlanner::DONE::DONE;
        }
        if (decided[i].state == DefaultPlanner::DONE::NOT_DONE)
        {
            decision.at(decided[i].loc) = i;
            next_states[i] = State(decided[i].loc, -1, -1);
        }

        if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1)
        {
            local_priority[i] = local_priority[i] + 10;
        }
    }
}

void MAPFPlanner::run_multistep_pibt_once_for_my_plan(std::vector<double>& local_priority,
                                                      std::vector<Action>& one_step_actions)
{
    std::vector<double> pibt_priority = local_priority;
    apply_orz_tidal_priority(pibt_priority);
    record_pibt_priority_debug(pibt_priority);

    std::sort(ids.begin(), ids.end(), [&](int a, int b) {
        return pibt_priority.at(a) > pibt_priority.at(b);
    });
    std::fill(occupied.begin(), occupied.end(), false);

    for (int i : ids)
    {
        if (decided[i].state == DefaultPlanner::DONE::NOT_DONE)
        {
            continue;
        }
        if (next_states[i].location == -1)
        {
            assert(prev_states[i].location >= 0 && prev_states[i].location < env->map.size());
            if (path_planning_method == "orz_tidal_highway")
            {
                causal_pibt_with_extra_weights(i, -1, prev_states, next_states,
                                               prev_decision, decision,
                                               occupied, trajLNS, extra_weights);
            }
            else
            {
                DefaultPlanner::causalPIBT(i, -1, prev_states, next_states,
                                           prev_decision, decision,
                                           occupied, trajLNS);
            }
        }
    }

    one_step_actions.resize(env->num_of_agents);
    for (int id : ids)
    {
        if (next_states.at(id).location != -1)
            decision.at(next_states.at(id).location) = -1;
        if (next_states.at(id).location >= 0)
        {
            decided.at(id) = DefaultPlanner::DCR({next_states.at(id).location, DefaultPlanner::DONE::NOT_DONE});
        }
        one_step_actions.at(id) = DefaultPlanner::getAction(prev_states.at(id), decided.at(id).loc, env);
        checked.at(id) = false;
    }

    for (int id = 0; id < env->num_of_agents; id++)
    {
        if (!checked.at(id) && one_step_actions.at(id) == Action::FW)
        {
            DefaultPlanner::moveCheck(id, checked, decided, one_step_actions, prev_decision);
        }
    }

    prev_states = next_states;
}

bool MAPFPlanner::single_lane_left_flow_active() const
{
    const SingleLaneBridgeLayout layout = detect_single_lane_bridge_layout(env);
    if (!layout.valid)
    {
        return false;
    }

    for (int aid = 0; aid < env->num_of_agents; aid++)
    {
        if (env->goal_locations[aid].empty())
        {
            continue;
        }
        const int curr_col = env->start_states[aid].location % env->cols;
        const int goal_col = env->goal_locations[aid].front().first % env->cols;
        if (goal_col >= layout.right_room_min_col && curr_col < layout.right_room_min_col)
        {
            return true;
        }
    }
    return false;
}

bool MAPFPlanner::single_lane_left_priority_forbids_move(int agent_id, int from_loc, int to_loc) const
{
    const SingleLaneBridgeLayout layout = detect_single_lane_bridge_layout(env);
    if (!layout.valid || !single_lane_left_flow_active())
    {
        return false;
    }
    if (agent_id < 0 || agent_id >= env->num_of_agents || env->goal_locations[agent_id].empty())
    {
        return false;
    }

    const int from_row = from_loc / env->cols;
    const int from_col = from_loc % env->cols;
    const int to_row = to_loc / env->cols;
    const int to_col = to_loc % env->cols;
    const int goal_col = env->goal_locations[agent_id].front().first % env->cols;

    const bool right_to_left_agent = goal_col <= layout.left_room_max_col;
    const bool entering_bridge_from_right = from_row == layout.bridge_row &&
                                            from_col == layout.right_room_min_col &&
                                            to_row == layout.bridge_row &&
                                            to_col == layout.right_room_min_col - 1;
    const bool entering_right_exit_cell = to_row == layout.bridge_row &&
                                          to_col == layout.right_room_min_col &&
                                          !(from_row == layout.bridge_row && from_col == layout.right_room_min_col);
    const bool waiting_on_right_exit_cell = from_row == layout.bridge_row &&
                                            from_col == layout.right_room_min_col &&
                                            to_row == layout.bridge_row &&
                                            to_col == layout.right_room_min_col;
    return right_to_left_agent &&
           (entering_bridge_from_right || entering_right_exit_cell || waiting_on_right_exit_cell);
}

bool MAPFPlanner::room_door_left_flow_active() const
{
    const RoomDoorLayout layout = detect_room_door_layout(env);
    if (!layout.valid)
    {
        return false;
    }

    for (int aid = 0; aid < env->num_of_agents; aid++)
    {
        if (env->goal_locations[aid].empty())
        {
            continue;
        }
        const int curr_col = env->start_states[aid].location % env->cols;
        const int goal_col = env->goal_locations[aid].front().first % env->cols;
        if (goal_col >= layout.right_room_min_col && curr_col < layout.right_room_min_col)
        {
            return true;
        }
    }
    return false;
}

bool MAPFPlanner::room_door_left_priority_forbids_move(int agent_id, int from_loc, int to_loc) const
{
    const RoomDoorLayout layout = detect_room_door_layout(env);
    if (!layout.valid || !room_door_left_flow_active())
    {
        return false;
    }
    if (agent_id < 0 || agent_id >= env->num_of_agents || env->goal_locations[agent_id].empty())
    {
        return false;
    }

    const int from_row = from_loc / env->cols;
    const int from_col = from_loc % env->cols;
    const int to_row = to_loc / env->cols;
    const int to_col = to_loc % env->cols;
    const int goal_col = env->goal_locations[agent_id].front().first % env->cols;

    const bool right_to_left_agent = goal_col <= layout.left_room_max_col;
    if (!right_to_left_agent)
    {
        return false;
    }

    const auto in_right_exit_buffer = [&](int row, int col) {
        return row >= layout.door_row - 1 &&
               row <= layout.door_row + 1 &&
               col >= layout.right_room_min_col &&
               col <= layout.right_room_min_col + 2;
    };
    const bool from_buffer = in_right_exit_buffer(from_row, from_col);
    const bool to_buffer = in_right_exit_buffer(to_row, to_col);
    if (to_buffer)
    {
        return true;
    }

    const bool entering_door_from_right = from_row == layout.door_row &&
                                          from_col == layout.right_room_min_col &&
                                          to_row == layout.door_row &&
                                          to_col == layout.wall_col;
    const bool leaving_buffer_toward_door = from_buffer && entering_door_from_right;
    return leaving_buffer_toward_door;
}

bool MAPFPlanner::room_door_down_flow_active() const
{
    const RoomDoorUpDownLayout layout = detect_room_door_up_down_layout(env);
    if (!layout.valid)
    {
        return false;
    }

    for (int aid = 0; aid < env->num_of_agents; aid++)
    {
        if (env->goal_locations[aid].empty())
        {
            continue;
        }
        const int curr_row = env->start_states[aid].location / env->cols;
        const int goal_row = env->goal_locations[aid].front().first / env->cols;
        if (goal_row >= layout.bottom_room_min_row && curr_row < layout.bottom_room_min_row)
        {
            return true;
        }
    }
    return false;
}

bool MAPFPlanner::room_door_down_priority_forbids_move(int agent_id, int from_loc, int to_loc) const
{
    const RoomDoorUpDownLayout layout = detect_room_door_up_down_layout(env);
    if (!layout.valid || !room_door_down_flow_active())
    {
        return false;
    }
    if (agent_id < 0 || agent_id >= env->num_of_agents || env->goal_locations[agent_id].empty())
    {
        return false;
    }

    const int from_row = from_loc / env->cols;
    const int from_col = from_loc % env->cols;
    const int to_row = to_loc / env->cols;
    const int to_col = to_loc % env->cols;
    const int goal_row = env->goal_locations[agent_id].front().first / env->cols;

    const bool upward_agent = goal_row <= layout.top_room_max_row;
    if (!upward_agent)
    {
        return false;
    }

    const auto in_bottom_exit_buffer = [&](int row, int col) {
        return row >= layout.bottom_room_min_row &&
               row <= layout.bottom_room_min_row + 2 &&
               col >= layout.door_col - 1 &&
               col <= layout.door_col + 1;
    };
    const bool from_buffer = in_bottom_exit_buffer(from_row, from_col);
    const bool to_buffer = in_bottom_exit_buffer(to_row, to_col);
    if (to_buffer)
    {
        return true;
    }

    const bool entering_door_from_bottom = from_row == layout.bottom_room_min_row &&
                                           from_col == layout.door_col &&
                                           to_row == layout.wall_row &&
                                           to_col == layout.door_col;
    const bool leaving_buffer_toward_door = from_buffer && entering_door_from_bottom;
    return leaving_buffer_toward_door;
}

int MAPFPlanner::room_c_down_priority_direction(int agent_id) const
{
    if (!is_room_map() || env == nullptr || agent_id < 0 || agent_id >= env->num_of_agents)
    {
        return 0;
    }

    if (agent_id < static_cast<int>(trajLNS.trajs.size()))
    {
        const auto& traj = trajLNS.trajs[agent_id];
        const int direction = room_c_path_crossing_direction(traj, env->cols);
        if (direction != 0)
        {
            return direction;
        }
    }

    return 0;
}

int MAPFPlanner::room_c_down_priority_direction_for_locs(int curr_loc, int goal_loc) const
{
    if (!is_room_map() || env == nullptr || curr_loc < 0 || goal_loc < 0)
    {
        return 0;
    }

    const int curr_row = curr_loc / env->cols;
    const int curr_col = curr_loc % env->cols;
    const int goal_row = goal_loc / env->cols;
    const int goal_col = goal_loc % env->cols;
    const bool touches_c_window = room_c_window_contains(curr_row, curr_col) ||
                                  room_c_window_contains(goal_row, goal_col);
    if (!touches_c_window)
    {
        return 0;
    }

    const bool from_top_side = curr_row <= ROOM_C_DOOR_ROW;
    const bool from_bottom_side = curr_row > ROOM_C_DOOR_ROW;
    const bool goal_top_side = goal_row < ROOM_C_DOOR_ROW;
    const bool goal_bottom_side = goal_row > ROOM_C_DOOR_ROW;

    if (from_top_side && goal_bottom_side)
    {
        return 1;
    }
    if (from_bottom_side && goal_top_side)
    {
        return -1;
    }
    return 0;
}

int MAPFPlanner::room_a_right_priority_direction(int agent_id) const
{
    if (!is_room_map() || env == nullptr || agent_id < 0 || agent_id >= env->num_of_agents)
    {
        return 0;
    }

    if (agent_id < static_cast<int>(trajLNS.trajs.size()))
    {
        const auto& traj = trajLNS.trajs[agent_id];
        const int direction = room_a_path_crossing_direction(traj, env->cols);
        if (direction != 0)
        {
            return direction;
        }
    }

    return 0;
}

int MAPFPlanner::room_c_preferred_direction_for_snapshot(
    const std::vector<State>& states,
    const std::vector<int>& task_schedule,
    const TaskPool& task_pool) const
{
    if ((path_planning_method != "room_c_tfo_periodic_vote_tidal_priority" &&
         path_planning_method != "room_c_tfo_down_priority" &&
         path_planning_method != "room_c_tfo_fixed_tidal_priority" &&
         path_planning_method != "room_c_pure_pibt_down_priority") ||
        !is_room_map() || env == nullptr)
    {
        return 0;
    }

    if (path_planning_method == "room_c_tfo_fixed_tidal_priority")
    {
        return room_c_periodic_preferred_direction();
    }

    int down_count = 0;
    int up_count = 0;
    const int agent_count = std::min<int>(states.size(), task_schedule.size());
    for (int aid = 0; aid < agent_count; aid++)
    {
        const int loc = states[aid].location;
        if (loc < 0)
        {
            continue;
        }
        const int row = loc / env->cols;
        const int col = loc % env->cols;
        if (!room_c_vote_buffer_contains(row, col))
        {
            continue;
        }

        const int task_id = task_schedule[aid];
        const auto task_it = task_pool.find(task_id);
        if (task_it == task_pool.end() ||
            task_it->second.idx_next_loc < 0 ||
            task_it->second.idx_next_loc >= static_cast<int>(task_it->second.locations.size()))
        {
            continue;
        }
        const int direction = room_c_down_priority_direction(aid);
        if (direction > 0)
        {
            down_count++;
        }
        else if (direction < 0)
        {
            up_count++;
        }
    }

    if (down_count > up_count)
    {
        return 1;
    }
    if (up_count > down_count)
    {
        return -1;
    }
    return 0;
}

bool MAPFPlanner::room_c_down_flow_active() const
{
    if ((path_planning_method != "room_c_tfo_periodic_vote_tidal_priority" &&
         path_planning_method != "room_c_tfo_down_priority" &&
         path_planning_method != "room_c_tfo_fixed_tidal_priority" &&
         path_planning_method != "room_c_pure_pibt_down_priority") ||
        !is_room_map())
    {
        return false;
    }
    return room_c_periodic_preferred_direction() != 0;
}

int MAPFPlanner::room_c_fixed_preferred_direction_at(int timestep) const
{
    const int period = std::max(1, room_c_priority_period);
    const int phase = std::max(0, timestep) / period;
    return (phase % 2 == 0) ? 1 : -1;
}

int MAPFPlanner::room_c_periodic_preferred_direction() const
{
    if ((path_planning_method != "room_c_tfo_periodic_vote_tidal_priority" &&
         path_planning_method != "room_c_tfo_down_priority" &&
         path_planning_method != "room_c_tfo_fixed_tidal_priority" &&
         path_planning_method != "room_c_pure_pibt_down_priority") ||
        !is_room_map() || env == nullptr)
    {
        return 0;
    }

    const int timestep = env->system_timestep >= 0 ? env->system_timestep : env->curr_timestep;
    const int period = std::max(1, room_c_priority_period);
    const int phase_start = (timestep / period) * period;
    if (path_planning_method == "room_c_tfo_fixed_tidal_priority")
    {
        room_c_priority_phase_start = phase_start;
        room_c_preferred_direction = room_c_fixed_preferred_direction_at(timestep);
        room_c_locked_down_vote_count = 0;
        room_c_locked_up_vote_count = 0;
        room_c_locked_agent_votes.assign(env->num_of_agents, 9);
        room_c_locked_agent_vote_locs.assign(env->num_of_agents, -1);
        return room_c_preferred_direction;
    }

    if (room_c_priority_phase_start == phase_start)
    {
        return room_c_preferred_direction;
    }

    int down_count = 0;
    int up_count = 0;
    room_c_locked_agent_votes.assign(env->num_of_agents, 9);
    room_c_locked_agent_vote_locs.assign(env->num_of_agents, -1);
    for (int aid = 0; aid < env->num_of_agents; aid++)
    {
        if (aid >= static_cast<int>(env->start_states.size()))
        {
            continue;
        }
        const int loc = env->start_states[aid].location;
        if (loc < 0)
        {
            continue;
        }
        const int row = loc / env->cols;
        const int col = loc % env->cols;
        if (!room_c_vote_buffer_contains(row, col))
        {
            continue;
        }

        room_c_locked_agent_votes[aid] = 0;
        room_c_locked_agent_vote_locs[aid] = loc;
        const int direction = room_c_down_priority_direction(aid);
        room_c_locked_agent_votes[aid] = direction;
        if (direction > 0)
        {
            down_count++;
        }
        else if (direction < 0)
        {
            up_count++;
        }
    }

    room_c_priority_phase_start = phase_start;
    room_c_locked_down_vote_count = down_count;
    room_c_locked_up_vote_count = up_count;
    if (down_count > up_count)
    {
        room_c_preferred_direction = 1;
    }
    else if (up_count > down_count)
    {
        room_c_preferred_direction = -1;
    }
    else
    {
        room_c_preferred_direction = 0;
    }
    return room_c_preferred_direction;
}

int MAPFPlanner::room_a_periodic_preferred_direction() const
{
    if (!ENABLE_ROOM_A_TIDAL_PRIORITY)
    {
        return 0;
    }

    if ((path_planning_method != "room_c_tfo_periodic_vote_tidal_priority" &&
         path_planning_method != "room_c_tfo_down_priority" &&
         path_planning_method != "room_c_tfo_fixed_tidal_priority" &&
         path_planning_method != "room_c_pure_pibt_down_priority") ||
        !is_room_map() || env == nullptr)
    {
        return 0;
    }

    const int timestep = env->system_timestep >= 0 ? env->system_timestep : env->curr_timestep;
    const int period = std::max(1, room_c_priority_period);
    const int phase_start = (timestep / period) * period;
    if (room_a_priority_phase_start == phase_start)
    {
        return room_a_preferred_direction;
    }

    int right_count = 0;
    int left_count = 0;
    room_a_locked_agent_votes.assign(env->num_of_agents, 9);
    room_a_locked_agent_vote_locs.assign(env->num_of_agents, -1);
    for (int aid = 0; aid < env->num_of_agents; aid++)
    {
        if (aid >= static_cast<int>(env->start_states.size()))
        {
            continue;
        }
        const int loc = env->start_states[aid].location;
        if (loc < 0)
        {
            continue;
        }
        const int row = loc / env->cols;
        const int col = loc % env->cols;
        if (!room_a_vote_buffer_contains(row, col))
        {
            continue;
        }

        room_a_locked_agent_votes[aid] = 0;
        room_a_locked_agent_vote_locs[aid] = loc;
        const int direction = room_a_right_priority_direction(aid);
        room_a_locked_agent_votes[aid] = direction;
        if (direction > 0)
        {
            right_count++;
        }
        else if (direction < 0)
        {
            left_count++;
        }
    }

    room_a_priority_phase_start = phase_start;
    room_a_locked_right_vote_count = right_count;
    room_a_locked_left_vote_count = left_count;
    if (right_count > left_count)
    {
        room_a_preferred_direction = 1;
    }
    else if (left_count > right_count)
    {
        room_a_preferred_direction = -1;
    }
    else
    {
        room_a_preferred_direction = 0;
    }
    return room_a_preferred_direction;
}

bool MAPFPlanner::room_a_right_flow_active() const
{
    if (!ENABLE_ROOM_A_TIDAL_PRIORITY)
    {
        return false;
    }

    if ((path_planning_method != "room_c_tfo_periodic_vote_tidal_priority" &&
         path_planning_method != "room_c_tfo_down_priority" &&
         path_planning_method != "room_c_tfo_fixed_tidal_priority" &&
         path_planning_method != "room_c_pure_pibt_down_priority") ||
        !is_room_map())
    {
        return false;
    }
    return room_a_periodic_preferred_direction() != 0;
}

bool MAPFPlanner::room_a_right_priority_forbids_move(int agent_id, int from_loc, int to_loc) const
{
    if (!ENABLE_ROOM_A_TIDAL_PRIORITY)
    {
        return false;
    }

    if ((path_planning_method != "room_c_tfo_periodic_vote_tidal_priority" &&
         path_planning_method != "room_c_tfo_down_priority" &&
         path_planning_method != "room_c_tfo_fixed_tidal_priority" &&
         path_planning_method != "room_c_pure_pibt_down_priority") ||
        !room_a_right_flow_active())
    {
        return false;
    }
    const int preferred_direction = room_a_periodic_preferred_direction();
    const int agent_direction = room_a_right_priority_direction(agent_id);
    if (preferred_direction == 0 || agent_direction == 0 || agent_direction == preferred_direction)
    {
        return false;
    }

    const int from_row = from_loc / env->cols;
    const int from_col = from_loc % env->cols;
    const int to_row = to_loc / env->cols;
    const int to_col = to_loc % env->cols;

    const bool from_buffer = room_a_reverse_buffer_contains(preferred_direction, from_row, from_col);
    const bool to_buffer = room_a_reverse_buffer_contains(preferred_direction, to_row, to_col);
    if (from_buffer && to_buffer)
    {
        return preferred_direction > 0 ? to_col < from_col : to_col > from_col;
    }
    if (to_buffer)
    {
        return true;
    }

    const bool entering_door_from_reverse_side =
        preferred_direction > 0
            ? (from_row == ROOM_A_DOOR_ROW &&
               from_col == ROOM_A_DOOR_COL - 1 &&
               to_row == ROOM_A_DOOR_ROW &&
               to_col == ROOM_A_DOOR_COL)
            : (from_row == ROOM_A_DOOR_ROW &&
               from_col == ROOM_A_DOOR_COL + 1 &&
               to_row == ROOM_A_DOOR_ROW &&
               to_col == ROOM_A_DOOR_COL);
    return from_buffer && entering_door_from_reverse_side;
}

bool MAPFPlanner::room_c_down_priority_forbids_move(int agent_id, int from_loc, int to_loc) const
{
    if ((path_planning_method != "room_c_tfo_periodic_vote_tidal_priority" &&
         path_planning_method != "room_c_tfo_down_priority" &&
         path_planning_method != "room_c_tfo_fixed_tidal_priority" &&
         path_planning_method != "room_c_pure_pibt_down_priority") ||
        !room_c_down_flow_active())
    {
        return false;
    }
    const int preferred_direction = room_c_periodic_preferred_direction();
    const int agent_direction = room_c_down_priority_direction(agent_id);
    if (preferred_direction == 0 || agent_direction == 0 || agent_direction == preferred_direction)
    {
        return false;
    }

    const int from_row = from_loc / env->cols;
    const int from_col = from_loc % env->cols;
    const int to_row = to_loc / env->cols;
    const int to_col = to_loc % env->cols;

    const bool from_buffer = room_c_reverse_buffer_contains(preferred_direction, from_row, from_col);
    const bool to_buffer = room_c_reverse_buffer_contains(preferred_direction, to_row, to_col);
    if (from_buffer && to_buffer)
    {
        return preferred_direction > 0 ? to_row < from_row : to_row > from_row;
    }
    if (to_buffer)
    {
        return true;
    }

    const bool entering_door_from_reverse_side =
        preferred_direction > 0
            ? (from_row == ROOM_C_DOOR_ROW + 1 &&
               from_col == ROOM_C_DOOR_COL &&
               to_row == ROOM_C_DOOR_ROW &&
               to_col == ROOM_C_DOOR_COL)
            : (from_row == ROOM_C_DOOR_ROW - 1 &&
               from_col == ROOM_C_DOOR_COL &&
               to_row == ROOM_C_DOOR_ROW &&
               to_col == ROOM_C_DOOR_COL);
    return from_buffer && entering_door_from_reverse_side;
}

bool MAPFPlanner::causal_pibt_with_room_c_down_priority(
    int curr_id,
    int higher_id,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    DefaultPlanner::TrajLNS& lns)
{
    assert(next_states[curr_id].location == -1);
    int prev_loc = prev_states[curr_id].location;
    int prev_orientation = prev_states[curr_id].orientation;
    int next[4] = {prev_loc + 1, prev_loc + lns.env->cols, prev_loc - 1, prev_loc - lns.env->cols};
    int orien_next_v = next[prev_orientation];

    assert(prev_loc >= 0 && prev_loc < lns.env->map.size());

    if (higher_id == -1)
    {
        occupied[prev_loc] = true;
    }

    const bool trace_this_agent = curr_id == pibt_decision_trace_agent_id;
    nlohmann::ordered_json trace_event;
    nlohmann::ordered_json trace_candidates = nlohmann::ordered_json::array();
    nlohmann::ordered_json trace_attempts = nlohmann::ordered_json::array();
    if (trace_this_agent)
    {
        const int timestep = debug_planner_timestep(env, pibt_priority_debug_timestep_override);
        trace_event["kind"] = "causal_pibt";
        trace_event["tick"] = timestep;
        trace_event["agent"] = curr_id;
        trace_event["higherAgent"] = higher_id;
        trace_event["prevLoc"] = debug_loc_json(env, prev_loc);
        trace_event["orientation"] = prev_orientation;
    }

    std::vector<int> neighbors;
    std::vector<DefaultPlanner::PIBT_C> successors;
    DefaultPlanner::getNeighborLocs(&(lns.neighbors), neighbors, prev_loc);
    const int prev_row = prev_loc / lns.env->cols;
    const int prev_col = prev_loc % lns.env->cols;
    const int preferred_direction = room_c_periodic_preferred_direction();
    const int curr_direction = room_c_down_priority_direction(curr_id);
    const bool evict_reverse_agent_c = preferred_direction != 0 &&
                                       curr_direction == -preferred_direction &&
                                       room_c_reverse_buffer_contains(preferred_direction, prev_row, prev_col);
    const int preferred_direction_a = ENABLE_ROOM_A_TIDAL_PRIORITY
        ? room_a_periodic_preferred_direction()
        : 0;
    const int curr_direction_a = ENABLE_ROOM_A_TIDAL_PRIORITY
        ? room_a_right_priority_direction(curr_id)
        : 0;
    const bool evict_reverse_agent_a = preferred_direction_a != 0 &&
                                       curr_direction_a == -preferred_direction_a &&
                                       room_a_reverse_buffer_contains(preferred_direction_a, prev_row, prev_col);
    const bool evict_reverse_agent = evict_reverse_agent_c || evict_reverse_agent_a;
    if (trace_this_agent)
    {
        trace_event["preferredDirection"] = preferred_direction;
        trace_event["agentDirection"] = curr_direction;
        trace_event["evictReverseAgent"] = evict_reverse_agent;
        trace_event["preferredDirectionA"] = preferred_direction_a;
        trace_event["agentDirectionA"] = curr_direction_a;
        trace_event["evictReverseAgentC"] = evict_reverse_agent_c;
        trace_event["evictReverseAgentA"] = evict_reverse_agent_a;
    }
    for (auto& neighbor : neighbors)
    {
        assert(DefaultPlanner::validateMove(prev_loc, neighbor, lns.env));
        if (room_c_down_priority_forbids_move(curr_id, prev_loc, neighbor) ||
            (ENABLE_ROOM_A_TIDAL_PRIORITY &&
             room_a_right_priority_forbids_move(curr_id, prev_loc, neighbor)))
        {
            if (trace_this_agent)
            {
                nlohmann::ordered_json candidate;
                candidate["loc"] = debug_loc_json(env, neighbor);
                candidate["forbiddenByDoorRule"] = true;
                trace_candidates.push_back(std::move(candidate));
            }
            continue;
        }
        int min_heuristic = DefaultPlanner::get_gp_h(lns, curr_id, neighbor);
        bool skipped_by_evict_direction = false;
        int neighbor_clearance = 0;
        int lateral_step = 0;
        if (evict_reverse_agent)
        {
            const int neighbor_row = neighbor / lns.env->cols;
            const int neighbor_col = neighbor % lns.env->cols;
            const bool moves_opposite_c = evict_reverse_agent_c &&
                ((preferred_direction > 0 && neighbor_row < prev_row) ||
                 (preferred_direction < 0 && neighbor_row > prev_row));
            const bool moves_opposite_a = evict_reverse_agent_a &&
                ((preferred_direction_a > 0 && neighbor_col < prev_col) ||
                 (preferred_direction_a < 0 && neighbor_col > prev_col));
            if (moves_opposite_c || moves_opposite_a)
            {
                skipped_by_evict_direction = true;
                if (trace_this_agent)
                {
                    nlohmann::ordered_json candidate;
                    candidate["loc"] = debug_loc_json(env, neighbor);
                    candidate["forbiddenByDoorRule"] = false;
                    candidate["skippedByEvictDirection"] = true;
                    candidate["baseHeuristic"] = min_heuristic;
                    trace_candidates.push_back(std::move(candidate));
                }
                continue;
            }
            if (evict_reverse_agent_c)
            {
                neighbor_clearance += room_c_clearance_score(neighbor_row, neighbor_col);
                lateral_step += neighbor_row == prev_row ? 1 : 0;
            }
            if (evict_reverse_agent_a)
            {
                neighbor_clearance += room_a_clearance_score(neighbor_row, neighbor_col);
                lateral_step += neighbor_col == prev_col ? 1 : 0;
            }
            min_heuristic = -100000 - neighbor_clearance - lateral_step;
        }
        if (trace_this_agent)
        {
            nlohmann::ordered_json candidate;
            candidate["loc"] = debug_loc_json(env, neighbor);
            candidate["forbiddenByDoorRule"] = false;
            candidate["skippedByEvictDirection"] = skipped_by_evict_direction;
            candidate["heuristic"] = min_heuristic;
            candidate["clearance"] = neighbor_clearance;
            candidate["lateralStep"] = lateral_step;
            trace_candidates.push_back(std::move(candidate));
        }
        successors.emplace_back(neighbor, min_heuristic, -1, rand());
    }

    if (!evict_reverse_agent || successors.empty())
    {
        int wait_heuristic = DefaultPlanner::get_gp_h(lns, curr_id, prev_loc);
        successors.emplace_back(prev_loc, wait_heuristic, -1, rand());
        if (trace_this_agent)
        {
            nlohmann::ordered_json candidate;
            candidate["loc"] = debug_loc_json(env, prev_loc);
            candidate["wait"] = true;
            candidate["heuristic"] = wait_heuristic;
            candidate["addedBecauseNoEvictOrNoSuccessor"] = true;
            trace_candidates.push_back(std::move(candidate));
        }
    }

    std::sort(successors.begin(), successors.end(),
              [&](DefaultPlanner::PIBT_C& a, DefaultPlanner::PIBT_C& b)
              {
                  if (a.heuristic == b.heuristic)
                  {
                      if (a.location == orien_next_v && b.location != orien_next_v)
                          return true;
                      if (a.location != orien_next_v && b.location == orien_next_v)
                          return false;
                      return a.tie_breaker < b.tie_breaker;
                  }
                  return a.heuristic < b.heuristic;
              });

    for (auto& next : successors)
    {
        nlohmann::ordered_json attempt;
        if (trace_this_agent)
        {
            attempt["loc"] = debug_loc_json(env, next.location);
            attempt["heuristic"] = next.heuristic;
            attempt["occupied"] = next.location >= 0 && next.location < static_cast<int>(occupied.size())
                ? occupied[next.location]
                : false;
            attempt["decisionAgent"] = next.location >= 0 && next.location < static_cast<int>(decision.size())
                ? decision[next.location]
                : -1;
            attempt["prevDecisionAgent"] = next.location >= 0 && next.location < static_cast<int>(prev_decision.size())
                ? prev_decision[next.location]
                : -1;
        }
        if (occupied[next.location] && !(higher_id == -1 && prev_loc == next.location))
        {
            if (trace_this_agent)
            {
                attempt["result"] = "skip_occupied";
                trace_attempts.push_back(std::move(attempt));
            }
            continue;
        }
        assert(DefaultPlanner::validateMove(prev_loc, next.location, lns.env));
        if (next.location == -1)
        {
            if (trace_this_agent)
            {
                attempt["result"] = "skip_invalid_loc";
                trace_attempts.push_back(std::move(attempt));
            }
            continue;
        }
        if (decision[next.location] != -1)
        {
            if (trace_this_agent)
            {
                attempt["result"] = "skip_already_decided";
                trace_attempts.push_back(std::move(attempt));
            }
            continue;
        }
        if (higher_id != -1 && prev_decision[next.location] == higher_id)
        {
            if (trace_this_agent)
            {
                attempt["result"] = "skip_back_edge_to_higher";
                trace_attempts.push_back(std::move(attempt));
            }
            continue;
        }

        next_states.at(curr_id) = State(next.location, -1, -1);
        decision.at(next.location) = curr_id;
        if (trace_this_agent)
        {
            attempt["selectedBeforeRecursion"] = true;
        }

        if (prev_decision.at(next.location) != -1 &&
            next_states.at(prev_decision.at(next.location)).location == -1)
        {
            int lower_id = prev_decision.at(next.location);
            if (trace_this_agent)
            {
                attempt["recursiveLowerAgent"] = lower_id;
            }
            if (!causal_pibt_with_room_c_down_priority(lower_id, curr_id, prev_states, next_states,
                                                       prev_decision, decision, occupied, lns))
            {
                if (trace_this_agent)
                {
                    attempt["recursiveResult"] = false;
                    attempt["result"] = "skip_recursive_failed";
                    trace_attempts.push_back(std::move(attempt));
                }
                continue;
            }
            if (trace_this_agent)
            {
                attempt["recursiveResult"] = true;
            }
        }

        if (trace_this_agent)
        {
            attempt["result"] = "selected";
            trace_attempts.push_back(std::move(attempt));
            trace_event["candidates"] = std::move(trace_candidates);
            trace_event["attempts"] = std::move(trace_attempts);
            trace_event["result"] = "success";
            trace_event["nextLoc"] = debug_loc_json(env, next.location);
            pibt_decision_trace.push_back(std::move(trace_event));
        }
        return true;
    }

    next_states.at(curr_id) = State(prev_loc, -1, -1);
    decision.at(prev_loc) = curr_id;
    if (trace_this_agent)
    {
        trace_event["candidates"] = std::move(trace_candidates);
        trace_event["attempts"] = std::move(trace_attempts);
        trace_event["result"] = "fallback_wait";
        trace_event["nextLoc"] = debug_loc_json(env, prev_loc);
        pibt_decision_trace.push_back(std::move(trace_event));
    }
    return false;
}

bool MAPFPlanner::causal_pibt_with_single_lane_left_priority(
    int curr_id,
    int higher_id,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<int>& prev_decision,
    std::vector<int>& decision,
    std::vector<bool>& occupied,
    DefaultPlanner::TrajLNS& lns)
{
    assert(next_states[curr_id].location == -1);
    int prev_loc = prev_states[curr_id].location;
    int prev_orientation = prev_states[curr_id].orientation;
    int next[4] = {prev_loc + 1, prev_loc + lns.env->cols, prev_loc - 1, prev_loc - lns.env->cols};
    int orien_next_v = next[prev_orientation];

    assert(prev_loc >= 0 && prev_loc < lns.env->map.size());

    if (higher_id == -1)
    {
        occupied[prev_loc] = true;
    }

    std::vector<int> neighbors;
    std::vector<DefaultPlanner::PIBT_C> successors;
    DefaultPlanner::getNeighborLocs(&(lns.neighbors), neighbors, prev_loc);
    for (auto& neighbor : neighbors)
    {
        assert(DefaultPlanner::validateMove(prev_loc, neighbor, lns.env));
        if (single_lane_left_priority_forbids_move(curr_id, prev_loc, neighbor) ||
            room_door_left_priority_forbids_move(curr_id, prev_loc, neighbor) ||
            room_door_down_priority_forbids_move(curr_id, prev_loc, neighbor))
        {
            continue;
        }
        int min_heuristic = DefaultPlanner::get_h(lns.env, neighbor, lns.tasks.at(curr_id));
        successors.emplace_back(neighbor, min_heuristic, -1, rand());
    }

    int wait_heuristic = DefaultPlanner::get_h(lns.env, prev_loc, lns.tasks.at(curr_id));
    successors.emplace_back(prev_loc, wait_heuristic, -1, rand());

    std::sort(successors.begin(), successors.end(),
              [&](DefaultPlanner::PIBT_C& a, DefaultPlanner::PIBT_C& b)
              {
                  if (a.heuristic == b.heuristic)
                  {
                      if (a.location == orien_next_v && b.location != orien_next_v)
                          return true;
                      if (a.location != orien_next_v && b.location == orien_next_v)
                          return false;
                      return a.tie_breaker < b.tie_breaker;
                  }
                  return a.heuristic < b.heuristic;
              });

    for (auto& next : successors)
    {
        if (occupied[next.location] && !(higher_id == -1 && prev_loc == next.location))
            continue;
        assert(DefaultPlanner::validateMove(prev_loc, next.location, lns.env));
        if (next.location == -1)
            continue;
        if (decision[next.location] != -1)
            continue;
        if (higher_id != -1 && prev_decision[next.location] == higher_id)
            continue;

        next_states.at(curr_id) = State(next.location, -1, -1);
        decision.at(next.location) = curr_id;

        if (prev_decision.at(next.location) != -1 &&
            next_states.at(prev_decision.at(next.location)).location == -1)
        {
            int lower_id = prev_decision.at(next.location);
            if (!causal_pibt_with_single_lane_left_priority(lower_id, curr_id, prev_states, next_states,
                                                            prev_decision, decision, occupied, lns))
            {
                continue;
            }
        }

        return true;
    }

    next_states.at(curr_id) = State(prev_loc, -1, -1);
    decision.at(prev_loc) = curr_id;
    return false;
}

void MAPFPlanner::run_single_lane_left_priority_pibt_once(std::vector<double>& local_priority,
                                                          std::vector<Action>& one_step_actions)
{
    std::vector<double> pibt_priority = local_priority;
    const SingleLaneBridgeLayout layout = detect_single_lane_bridge_layout(env);
    if (layout.valid && single_lane_left_flow_active())
    {
        for (int aid = 0; aid < env->num_of_agents; aid++)
        {
            if (env->goal_locations[aid].empty())
            {
                continue;
            }
            const int curr_col = env->start_states[aid].location % env->cols;
            const int goal_col = env->goal_locations[aid].front().first % env->cols;
            if (goal_col >= layout.right_room_min_col && curr_col < layout.right_room_min_col)
            {
                pibt_priority[aid] += 20.0;
            }
            else if (goal_col <= layout.left_room_max_col &&
                     curr_col >= layout.right_room_min_col - 1)
            {
                pibt_priority[aid] -= 20.0;
            }
        }
    }

    std::sort(ids.begin(), ids.end(), [&](int a, int b) {
        return pibt_priority.at(a) > pibt_priority.at(b);
    });
    std::fill(occupied.begin(), occupied.end(), false);

    for (int i : ids)
    {
        if (decided[i].state == DefaultPlanner::DONE::NOT_DONE)
        {
            continue;
        }
        if (next_states[i].location == -1)
        {
            assert(prev_states[i].location >= 0 && prev_states[i].location < env->map.size());
            causal_pibt_with_single_lane_left_priority(i, -1, prev_states, next_states,
                                                       prev_decision, decision,
                                                       occupied, trajLNS);
        }
    }

    one_step_actions.resize(env->num_of_agents);
    for (int id : ids)
    {
        if (next_states.at(id).location != -1)
            decision.at(next_states.at(id).location) = -1;
        if (next_states.at(id).location >= 0)
        {
            decided.at(id) = DefaultPlanner::DCR({next_states.at(id).location, DefaultPlanner::DONE::NOT_DONE});
        }
        one_step_actions.at(id) = DefaultPlanner::getAction(prev_states.at(id), decided.at(id).loc, env);
        checked.at(id) = false;
    }

    for (int id = 0; id < env->num_of_agents; id++)
    {
        if (!checked.at(id) && one_step_actions.at(id) == Action::FW)
        {
            DefaultPlanner::moveCheck(id, checked, decided, one_step_actions, prev_decision);
        }
    }

    prev_states = next_states;
}

void MAPFPlanner::run_room_door_left_priority_pibt_once(std::vector<double>& local_priority,
                                                        std::vector<Action>& one_step_actions)
{
    std::vector<double> pibt_priority = local_priority;
    const RoomDoorLayout layout = detect_room_door_layout(env);
    if (layout.valid && room_door_left_flow_active())
    {
        for (int aid = 0; aid < env->num_of_agents; aid++)
        {
            if (env->goal_locations[aid].empty())
            {
                continue;
            }
            const int curr_col = env->start_states[aid].location % env->cols;
            const int goal_col = env->goal_locations[aid].front().first % env->cols;
            if (goal_col >= layout.right_room_min_col && curr_col < layout.right_room_min_col)
            {
                pibt_priority[aid] += 20.0;
            }
            else if (goal_col <= layout.left_room_max_col &&
                     curr_col >= layout.wall_col)
            {
                pibt_priority[aid] -= 20.0;
            }
        }
    }

    std::sort(ids.begin(), ids.end(), [&](int a, int b) {
        return pibt_priority.at(a) > pibt_priority.at(b);
    });
    std::fill(occupied.begin(), occupied.end(), false);

    for (int i : ids)
    {
        if (decided[i].state == DefaultPlanner::DONE::NOT_DONE)
        {
            continue;
        }
        if (next_states[i].location == -1)
        {
            assert(prev_states[i].location >= 0 && prev_states[i].location < env->map.size());
            causal_pibt_with_single_lane_left_priority(i, -1, prev_states, next_states,
                                                       prev_decision, decision,
                                                       occupied, trajLNS);
        }
    }

    one_step_actions.resize(env->num_of_agents);
    for (int id : ids)
    {
        if (next_states.at(id).location != -1)
            decision.at(next_states.at(id).location) = -1;
        if (next_states.at(id).location >= 0)
        {
            decided.at(id) = DefaultPlanner::DCR({next_states.at(id).location, DefaultPlanner::DONE::NOT_DONE});
        }
        one_step_actions.at(id) = DefaultPlanner::getAction(prev_states.at(id), decided.at(id).loc, env);
        checked.at(id) = false;
    }

    for (int id = 0; id < env->num_of_agents; id++)
    {
        if (!checked.at(id) && one_step_actions.at(id) == Action::FW)
        {
            DefaultPlanner::moveCheck(id, checked, decided, one_step_actions, prev_decision);
        }
    }

    prev_states = next_states;
}

void MAPFPlanner::run_room_door_down_priority_pibt_once(std::vector<double>& local_priority,
                                                        std::vector<Action>& one_step_actions)
{
    std::vector<double> pibt_priority = local_priority;
    const RoomDoorUpDownLayout layout = detect_room_door_up_down_layout(env);
    if (layout.valid && room_door_down_flow_active())
    {
        for (int aid = 0; aid < env->num_of_agents; aid++)
        {
            if (env->goal_locations[aid].empty())
            {
                continue;
            }
            const int curr_row = env->start_states[aid].location / env->cols;
            const int goal_row = env->goal_locations[aid].front().first / env->cols;
            if (goal_row >= layout.bottom_room_min_row && curr_row < layout.bottom_room_min_row)
            {
                pibt_priority[aid] += 20.0;
            }
            else if (goal_row <= layout.top_room_max_row &&
                     curr_row >= layout.wall_row)
            {
                pibt_priority[aid] -= 20.0;
            }
        }
    }

    std::sort(ids.begin(), ids.end(), [&](int a, int b) {
        return pibt_priority.at(a) > pibt_priority.at(b);
    });
    std::fill(occupied.begin(), occupied.end(), false);

    for (int i : ids)
    {
        if (decided[i].state == DefaultPlanner::DONE::NOT_DONE)
        {
            continue;
        }
        if (next_states[i].location == -1)
        {
            assert(prev_states[i].location >= 0 && prev_states[i].location < env->map.size());
            causal_pibt_with_single_lane_left_priority(i, -1, prev_states, next_states,
                                                       prev_decision, decision,
                                                       occupied, trajLNS);
        }
    }

    one_step_actions.resize(env->num_of_agents);
    for (int id : ids)
    {
        if (next_states.at(id).location != -1)
            decision.at(next_states.at(id).location) = -1;
        if (next_states.at(id).location >= 0)
        {
            decided.at(id) = DefaultPlanner::DCR({next_states.at(id).location, DefaultPlanner::DONE::NOT_DONE});
        }
        one_step_actions.at(id) = DefaultPlanner::getAction(prev_states.at(id), decided.at(id).loc, env);
        checked.at(id) = false;
    }

    for (int id = 0; id < env->num_of_agents; id++)
    {
        if (!checked.at(id) && one_step_actions.at(id) == Action::FW)
        {
            DefaultPlanner::moveCheck(id, checked, decided, one_step_actions, prev_decision);
        }
    }

    prev_states = next_states;
}

void MAPFPlanner::run_room_c_periodic_vote_tidal_priority_pibt_once(std::vector<double>& local_priority,
                                                                    std::vector<Action>& one_step_actions)
{
    std::vector<double> pibt_priority = local_priority;
    const int preferred_direction = room_c_periodic_preferred_direction();
    const int preferred_direction_a = ENABLE_ROOM_A_TIDAL_PRIORITY
        ? room_a_periodic_preferred_direction()
        : 0;
    if (preferred_direction != 0)
    {
        for (int aid = 0; aid < env->num_of_agents; aid++)
        {
            const int direction = room_c_down_priority_direction(aid);
            if (direction == preferred_direction)
            {
                pibt_priority[aid] += ROOM_C_DOWN_PRIORITY_DELTA;
            }
            else if (direction == -preferred_direction)
            {
                pibt_priority[aid] -= ROOM_C_DOWN_PRIORITY_DELTA;
            }
        }
    }
    if (ENABLE_ROOM_A_TIDAL_PRIORITY && preferred_direction_a != 0)
    {
        for (int aid = 0; aid < env->num_of_agents; aid++)
        {
            const int direction = room_a_right_priority_direction(aid);
            if (direction == preferred_direction_a)
            {
                pibt_priority[aid] += ROOM_A_RIGHT_PRIORITY_DELTA;
            }
            else if (direction == -preferred_direction_a)
            {
                pibt_priority[aid] -= ROOM_A_RIGHT_PRIORITY_DELTA;
            }
        }
    }
    std::sort(ids.begin(), ids.end(), [&](int a, int b) {
        return pibt_priority.at(a) > pibt_priority.at(b);
    });
    std::fill(occupied.begin(), occupied.end(), false);

    int trace_rank = -1;
    if (pibt_decision_trace_agent_id >= 0 &&
        pibt_decision_trace_agent_id < env->num_of_agents)
    {
        auto rank_it = std::find(ids.begin(), ids.end(), pibt_decision_trace_agent_id);
        if (rank_it != ids.end())
        {
            trace_rank = static_cast<int>(std::distance(ids.begin(), rank_it));
        }
        nlohmann::ordered_json loop_event;
        loop_event["kind"] = "room_c_loop_before_pibt";
        loop_event["tick"] = debug_planner_timestep(env, pibt_priority_debug_timestep_override);
        loop_event["agent"] = pibt_decision_trace_agent_id;
        loop_event["rank"] = trace_rank;
        loop_event["priority"] = pibt_priority[pibt_decision_trace_agent_id];
        loop_event["preferredDirection"] = preferred_direction;
        loop_event["agentDirection"] = room_c_down_priority_direction(pibt_decision_trace_agent_id);
        loop_event["decidedState"] = static_cast<int>(decided[pibt_decision_trace_agent_id].state);
        loop_event["decidedLoc"] = debug_loc_json(env, decided[pibt_decision_trace_agent_id].loc);
        loop_event["prevLoc"] = debug_loc_json(env, prev_states[pibt_decision_trace_agent_id].location);
        loop_event["nextLocBefore"] = debug_loc_json(env, next_states[pibt_decision_trace_agent_id].location);
        pibt_decision_trace.push_back(std::move(loop_event));
    }

    for (int i : ids)
    {
        if (decided[i].state == DefaultPlanner::DONE::NOT_DONE)
        {
            continue;
        }
        if (next_states[i].location == -1)
        {
            assert(prev_states[i].location >= 0 && prev_states[i].location < env->map.size());
            causal_pibt_with_room_c_down_priority(i, -1, prev_states, next_states,
                                                  prev_decision, decision,
                                                  occupied, trajLNS);
        }
    }

    if (pibt_decision_trace_agent_id >= 0 &&
        pibt_decision_trace_agent_id < env->num_of_agents)
    {
        nlohmann::ordered_json loop_event;
        loop_event["kind"] = "room_c_loop_after_pibt";
        loop_event["tick"] = debug_planner_timestep(env, pibt_priority_debug_timestep_override);
        loop_event["agent"] = pibt_decision_trace_agent_id;
        loop_event["rank"] = trace_rank;
        loop_event["prevLoc"] = debug_loc_json(env, prev_states[pibt_decision_trace_agent_id].location);
        loop_event["nextLocAfterPibt"] = debug_loc_json(env, next_states[pibt_decision_trace_agent_id].location);
        loop_event["decisionAtNextLoc"] =
            next_states[pibt_decision_trace_agent_id].location >= 0 &&
            next_states[pibt_decision_trace_agent_id].location < static_cast<int>(decision.size())
                ? decision[next_states[pibt_decision_trace_agent_id].location]
                : -1;
        pibt_decision_trace.push_back(std::move(loop_event));
    }

    one_step_actions.resize(env->num_of_agents);
    for (int id : ids)
    {
        if (next_states.at(id).location != -1)
            decision.at(next_states.at(id).location) = -1;
        if (next_states.at(id).location >= 0)
        {
            decided.at(id) = DefaultPlanner::DCR({next_states.at(id).location, DefaultPlanner::DONE::NOT_DONE});
        }
        one_step_actions.at(id) = DefaultPlanner::getAction(prev_states.at(id), decided.at(id).loc, env);
        checked.at(id) = false;
    }

    Action trace_action_before_move_check = Action::NA;
    if (pibt_decision_trace_agent_id >= 0 &&
        pibt_decision_trace_agent_id < static_cast<int>(one_step_actions.size()))
    {
        trace_action_before_move_check = one_step_actions[pibt_decision_trace_agent_id];
    }

    for (int id = 0; id < env->num_of_agents; id++)
    {
        if (!checked.at(id) && one_step_actions.at(id) == Action::FW)
        {
            DefaultPlanner::moveCheck(id, checked, decided, one_step_actions, prev_decision);
        }
    }

    if (pibt_decision_trace_agent_id >= 0 &&
        pibt_decision_trace_agent_id < env->num_of_agents)
    {
        nlohmann::ordered_json action_event;
        action_event["kind"] = "room_c_action_after_move_check";
        action_event["tick"] = debug_planner_timestep(env, pibt_priority_debug_timestep_override);
        action_event["agent"] = pibt_decision_trace_agent_id;
        action_event["prevLoc"] = debug_loc_json(env, prev_states[pibt_decision_trace_agent_id].location);
        action_event["decidedLoc"] = debug_loc_json(env, decided[pibt_decision_trace_agent_id].loc);
        action_event["nextLoc"] = debug_loc_json(env, next_states[pibt_decision_trace_agent_id].location);
        action_event["actionBeforeMoveCheck"] = debug_action_name(trace_action_before_move_check);
        action_event["actionAfterMoveCheck"] = debug_action_name(one_step_actions[pibt_decision_trace_agent_id]);
        action_event["checked"] = checked[pibt_decision_trace_agent_id];
        pibt_decision_trace.push_back(std::move(action_event));
    }

    prev_states = next_states;
}

void MAPFPlanner::record_room_c_direction_debug(int preferred_direction)
{
    const int timestep = debug_planner_timestep(env, pibt_priority_debug_timestep_override);
    if (timestep < 0)
    {
        return;
    }
    if (timestep >= static_cast<int>(room_c_direction_debug_by_timestep.size()))
    {
        room_c_direction_debug_by_timestep.resize(timestep + 1, 0);
    }
    room_c_direction_debug_by_timestep[timestep] = preferred_direction;
    if (timestep >= static_cast<int>(room_c_down_vote_debug_by_timestep.size()))
    {
        room_c_down_vote_debug_by_timestep.resize(timestep + 1, 0);
        room_c_up_vote_debug_by_timestep.resize(timestep + 1, 0);
    }
    room_c_down_vote_debug_by_timestep[timestep] = 0;
    room_c_up_vote_debug_by_timestep[timestep] = 0;
    if (timestep >= static_cast<int>(room_c_agent_vote_debug_by_timestep.size()))
    {
        room_c_agent_vote_debug_by_timestep.resize(timestep + 1);
    }
    room_c_agent_vote_debug_by_timestep[timestep].assign(
        env == nullptr ? 0 : env->num_of_agents, 9);
    if (timestep >= static_cast<int>(room_c_agent_vote_loc_debug_by_timestep.size()))
    {
        room_c_agent_vote_loc_debug_by_timestep.resize(timestep + 1);
    }
    room_c_agent_vote_loc_debug_by_timestep[timestep].assign(
        env == nullptr ? 0 : env->num_of_agents, -1);
}

void MAPFPlanner::record_pibt_priority_debug(const std::vector<double>& pibt_priority)
{
    const int timestep = debug_planner_timestep(env, pibt_priority_debug_timestep_override);
    if (timestep < 0)
    {
        return;
    }
    if (timestep >= static_cast<int>(pibt_priority_debug_by_timestep.size()))
    {
        pibt_priority_debug_by_timestep.resize(timestep + 1);
    }
    pibt_priority_debug_by_timestep[timestep] = pibt_priority;
}

void MAPFPlanner::record_effective_priority_debug(
    int timestep,
    const std::vector<State>& states,
    const std::vector<int>& task_schedule,
    const TaskPool& task_pool)
{
    if (timestep < 0 || env == nullptr || states.empty())
    {
        return;
    }

    if ((path_planning_method == "room_c_tfo_periodic_vote_tidal_priority" ||
         path_planning_method == "room_c_tfo_down_priority" ||
         path_planning_method == "room_c_tfo_fixed_tidal_priority" ||
         path_planning_method == "room_c_pure_pibt_down_priority") &&
        !trajLNS.trajs.empty())
    {
        if (guide_path_debug_timeline.size() < static_cast<size_t>(env->num_of_agents))
        {
            guide_path_debug_timeline.resize(env->num_of_agents);
        }
        if (last_guide_path_debug.size() < static_cast<size_t>(env->num_of_agents))
        {
            last_guide_path_debug.resize(env->num_of_agents);
        }
        const int guide_agent_count = std::min<int>(env->num_of_agents, trajLNS.trajs.size());
        for (int aid = 0; aid < guide_agent_count; aid++)
        {
            const std::vector<int>& path = trajLNS.trajs[aid];
            if (path.empty() || path == last_guide_path_debug[aid])
            {
                continue;
            }
            guide_path_debug_timeline[aid].push_back({timestep, path});
            last_guide_path_debug[aid] = path;
        }
    }

    const int agent_count = std::min<int>(env->num_of_agents, states.size());
    const int original_system_timestep = env->system_timestep;
    env->system_timestep = timestep;
    const int preferred_direction = room_c_periodic_preferred_direction();
    const int preferred_direction_a = ENABLE_ROOM_A_TIDAL_PRIORITY
        ? room_a_periodic_preferred_direction()
        : 0;
    env->system_timestep = original_system_timestep;
    const int down_vote_count = room_c_locked_down_vote_count;
    const int up_vote_count = room_c_locked_up_vote_count;
    const int right_vote_count = ENABLE_ROOM_A_TIDAL_PRIORITY ? room_a_locked_right_vote_count : 0;
    const int left_vote_count = ENABLE_ROOM_A_TIDAL_PRIORITY ? room_a_locked_left_vote_count : 0;
    std::vector<int> agent_votes(agent_count, 9);
    std::vector<int> agent_vote_locs(agent_count, -1);
    std::vector<int> agent_votes_a(agent_count, 9);
    std::vector<int> agent_vote_locs_a(agent_count, -1);
    if (!room_c_locked_agent_votes.empty())
    {
        const int copy_count = std::min<int>(agent_count, room_c_locked_agent_votes.size());
        for (int aid = 0; aid < copy_count; aid++)
        {
            agent_votes[aid] = room_c_locked_agent_votes[aid];
        }
    }
    if (!room_c_locked_agent_vote_locs.empty())
    {
        const int copy_count = std::min<int>(agent_count, room_c_locked_agent_vote_locs.size());
        for (int aid = 0; aid < copy_count; aid++)
        {
            agent_vote_locs[aid] = room_c_locked_agent_vote_locs[aid];
        }
    }
    if (ENABLE_ROOM_A_TIDAL_PRIORITY && !room_a_locked_agent_votes.empty())
    {
        const int copy_count = std::min<int>(agent_count, room_a_locked_agent_votes.size());
        for (int aid = 0; aid < copy_count; aid++)
        {
            agent_votes_a[aid] = room_a_locked_agent_votes[aid];
        }
    }
    if (ENABLE_ROOM_A_TIDAL_PRIORITY && !room_a_locked_agent_vote_locs.empty())
    {
        const int copy_count = std::min<int>(agent_count, room_a_locked_agent_vote_locs.size());
        for (int aid = 0; aid < copy_count; aid++)
        {
            agent_vote_locs_a[aid] = room_a_locked_agent_vote_locs[aid];
        }
    }
    std::vector<double> pibt_priority(agent_count, 0.0);

    std::vector<double>& effective_priority_debug_state =
        effective_priority_debug_state_by_planner[this];
    std::vector<int>& effective_priority_debug_goal_locs =
        effective_priority_debug_goal_locs_by_planner[this];

    if (effective_priority_debug_state.size() < static_cast<size_t>(agent_count))
    {
        effective_priority_debug_state.resize(agent_count, 0.0);
    }
    if (effective_priority_debug_goal_locs.size() < static_cast<size_t>(agent_count))
    {
        effective_priority_debug_goal_locs.resize(agent_count, -1);
    }

    for (int aid = 0; aid < agent_count; aid++)
    {
        const double initial_priority = aid < static_cast<int>(initial_priorities.size())
            ? initial_priorities[aid]
            : 0.0;

        int goal_loc = -1;
        if (aid < static_cast<int>(task_schedule.size()))
        {
            const int task_id = task_schedule[aid];
            const auto task_it = task_pool.find(task_id);
            if (task_it != task_pool.end() &&
                task_it->second.idx_next_loc >= 0 &&
                task_it->second.idx_next_loc < static_cast<int>(task_it->second.locations.size()))
            {
                goal_loc = task_it->second.locations[task_it->second.idx_next_loc];
            }
        }

        if (goal_loc < 0 || effective_priority_debug_goal_locs[aid] != goal_loc)
        {
            effective_priority_debug_state[aid] = initial_priority;
        }
        else
        {
            effective_priority_debug_state[aid] += 1.0;
        }
        effective_priority_debug_goal_locs[aid] = goal_loc;

        double priority = effective_priority_debug_state[aid];
        if (goal_loc >= 0)
        {
            int free_neighbor_count = 0;
            const int curr_loc = states[aid].location;
            if (curr_loc >= 0 && curr_loc < static_cast<int>(env->map.size()))
            {
                const int row = curr_loc / env->cols;
                const int col = curr_loc % env->cols;
                const std::array<std::pair<int, int>, 4> offsets = {
                    std::make_pair(-1, 0),
                    std::make_pair(1, 0),
                    std::make_pair(0, -1),
                    std::make_pair(0, 1),
                };
                for (const auto& [dr, dc] : offsets)
                {
                    const int nr = row + dr;
                    const int nc = col + dc;
                    if (nr >= 0 && nr < env->rows && nc >= 0 && nc < env->cols &&
                        env->map[nr * env->cols + nc] == 0)
                    {
                        free_neighbor_count++;
                    }
                }
            }
            if (free_neighbor_count == 1)
            {
                priority += 10.0;
            }

            const int direction = room_c_down_priority_direction(aid);
            if (preferred_direction != 0 && direction == preferred_direction)
            {
                priority += ROOM_C_DOWN_PRIORITY_DELTA;
            }
            else if (preferred_direction != 0 && direction == -preferred_direction)
            {
                priority -= ROOM_C_DOWN_PRIORITY_DELTA;
            }
            if (ENABLE_ROOM_A_TIDAL_PRIORITY)
            {
                const int direction_a = room_a_right_priority_direction(aid);
                if (preferred_direction_a != 0 && direction_a == preferred_direction_a)
                {
                    priority += ROOM_A_RIGHT_PRIORITY_DELTA;
                }
                else if (preferred_direction_a != 0 && direction_a == -preferred_direction_a)
                {
                    priority -= ROOM_A_RIGHT_PRIORITY_DELTA;
                }
            }
        }

        pibt_priority[aid] = priority;
    }

    if (timestep >= static_cast<int>(pibt_priority_debug_by_timestep.size()))
    {
        pibt_priority_debug_by_timestep.resize(timestep + 1);
    }
    pibt_priority_debug_by_timestep[timestep] = std::move(pibt_priority);

    if (timestep >= static_cast<int>(room_c_direction_debug_by_timestep.size()))
    {
        room_c_direction_debug_by_timestep.resize(timestep + 1, 0);
    }
    room_c_direction_debug_by_timestep[timestep] = preferred_direction;
    if (timestep >= static_cast<int>(room_c_down_vote_debug_by_timestep.size()))
    {
        room_c_down_vote_debug_by_timestep.resize(timestep + 1, 0);
        room_c_up_vote_debug_by_timestep.resize(timestep + 1, 0);
    }
    room_c_down_vote_debug_by_timestep[timestep] = down_vote_count;
    room_c_up_vote_debug_by_timestep[timestep] = up_vote_count;
    if (timestep >= static_cast<int>(room_c_agent_vote_debug_by_timestep.size()))
    {
        room_c_agent_vote_debug_by_timestep.resize(timestep + 1);
    }
    room_c_agent_vote_debug_by_timestep[timestep] = std::move(agent_votes);
    if (timestep >= static_cast<int>(room_c_agent_vote_loc_debug_by_timestep.size()))
    {
        room_c_agent_vote_loc_debug_by_timestep.resize(timestep + 1);
    }
    room_c_agent_vote_loc_debug_by_timestep[timestep] = std::move(agent_vote_locs);

    if (ENABLE_ROOM_A_TIDAL_PRIORITY && timestep >= static_cast<int>(room_a_direction_debug_by_timestep.size()))
    {
        room_a_direction_debug_by_timestep.resize(timestep + 1, 0);
    }
    if (ENABLE_ROOM_A_TIDAL_PRIORITY)
    {
        room_a_direction_debug_by_timestep[timestep] = preferred_direction_a;
    }
    if (ENABLE_ROOM_A_TIDAL_PRIORITY && timestep >= static_cast<int>(room_a_right_vote_debug_by_timestep.size()))
    {
        room_a_right_vote_debug_by_timestep.resize(timestep + 1, 0);
        room_a_left_vote_debug_by_timestep.resize(timestep + 1, 0);
    }
    if (ENABLE_ROOM_A_TIDAL_PRIORITY)
    {
        room_a_right_vote_debug_by_timestep[timestep] = right_vote_count;
        room_a_left_vote_debug_by_timestep[timestep] = left_vote_count;
    }
    if (ENABLE_ROOM_A_TIDAL_PRIORITY && timestep >= static_cast<int>(room_a_agent_vote_debug_by_timestep.size()))
    {
        room_a_agent_vote_debug_by_timestep.resize(timestep + 1);
    }
    if (ENABLE_ROOM_A_TIDAL_PRIORITY)
    {
        room_a_agent_vote_debug_by_timestep[timestep] = std::move(agent_votes_a);
    }
    if (ENABLE_ROOM_A_TIDAL_PRIORITY && timestep >= static_cast<int>(room_a_agent_vote_loc_debug_by_timestep.size()))
    {
        room_a_agent_vote_loc_debug_by_timestep.resize(timestep + 1);
    }
    if (ENABLE_ROOM_A_TIDAL_PRIORITY)
    {
        room_a_agent_vote_loc_debug_by_timestep[timestep] = std::move(agent_vote_locs_a);
    }
}

nlohmann::ordered_json MAPFPlanner::guide_path_debug_to_json(int requested_ticks_to_write) const
{
    nlohmann::ordered_json root = nlohmann::ordered_json::array();
    if (path_planning_method != "room_c_tfo_periodic_vote_tidal_priority" &&
        path_planning_method != "room_c_tfo_down_priority" &&
        path_planning_method != "room_c_tfo_fixed_tidal_priority" &&
        path_planning_method != "room_c_pure_pibt_down_priority")
    {
        return root;
    }

    const int ticks_to_write = requested_ticks_to_write;
    for (const auto& agent_timeline : guide_path_debug_timeline)
    {
        nlohmann::ordered_json timeline = nlohmann::ordered_json::array();
        for (const auto& [tick, path] : agent_timeline)
        {
            if (ticks_to_write >= 0 && tick > ticks_to_write)
            {
                continue;
            }
            nlohmann::ordered_json item;
            item["tick"] = tick;
            nlohmann::ordered_json path_json = nlohmann::ordered_json::array();
            for (int loc : path)
            {
                path_json.push_back(loc);
            }
            item["path"] = std::move(path_json);
            timeline.push_back(std::move(item));
        }
        root.push_back(std::move(timeline));
    }
    return root;
}

nlohmann::ordered_json MAPFPlanner::pibt_decision_trace_to_json(int requested_ticks_to_write) const
{
    nlohmann::ordered_json root = nlohmann::ordered_json::array();
    for (const auto& event : pibt_decision_trace)
    {
        if (requested_ticks_to_write >= 0 &&
            event.contains("tick") &&
            event["tick"].is_number_integer() &&
            event["tick"].get<int>() > requested_ticks_to_write)
        {
            continue;
        }
        root.push_back(event);
    }
    return root;
}

nlohmann::ordered_json MAPFPlanner::pibt_priority_debug_to_json() const
{
    return pibt_priority_debug_to_json(-1);
}

nlohmann::ordered_json MAPFPlanner::pibt_priority_debug_to_json(int requested_ticks_to_write) const
{
    nlohmann::ordered_json root = nlohmann::ordered_json::array();
    std::vector<double> last_priorities;
    int ticks_to_write = static_cast<int>(pibt_priority_debug_by_timestep.size());
    if (requested_ticks_to_write > ticks_to_write)
    {
        ticks_to_write = requested_ticks_to_write;
    }
    if (env != nullptr)
    {
        ticks_to_write = std::max(ticks_to_write, env->curr_timestep + 1);
    }
    for (int tick = 0; tick < ticks_to_write; tick++)
    {
        const std::vector<double>& priorities_at_tick =
            tick < static_cast<int>(pibt_priority_debug_by_timestep.size())
                ? pibt_priority_debug_by_timestep[tick]
                : last_priorities;
        nlohmann::ordered_json row = nlohmann::ordered_json::array();
        const std::vector<double>& priorities_to_write =
            priorities_at_tick.empty() && !last_priorities.empty() ? last_priorities : priorities_at_tick;
        for (double priority : priorities_to_write)
        {
            row.push_back(priority);
        }
        root.push_back(row);
        if (!priorities_at_tick.empty())
        {
            last_priorities = priorities_at_tick;
        }
    }
    return root;
}

nlohmann::ordered_json MAPFPlanner::debug_overlays_to_json() const
{
    nlohmann::ordered_json overlays = nlohmann::ordered_json::array();
    const bool room_tidal_debug =
        path_planning_method == "room_c_tfo_periodic_vote_tidal_priority" ||
        path_planning_method == "room_c_tfo_down_priority" ||
        path_planning_method == "room_c_tfo_fixed_tidal_priority" ||
        path_planning_method == "room_c_pure_pibt_down_priority";
    const bool room_parking_debug = path_planning_method == "room_region_idle_parking";

    if (!room_tidal_debug && !room_parking_debug)
    {
        return overlays;
    }

    if (path_planning_method != "room_c_tfo_periodic_vote_tidal_priority" &&
        path_planning_method != "room_c_tfo_down_priority" &&
        path_planning_method != "room_c_tfo_fixed_tidal_priority" &&
        path_planning_method != "room_c_pure_pibt_down_priority" &&
        path_planning_method != "room_region_idle_parking")
    {
        return overlays;
    }

    auto add_rect = [&](const std::string& name, int min_row, int max_row,
                        int min_col, int max_col, const std::string& color) {
        nlohmann::ordered_json item;
        item["name"] = name;
        item["kind"] = "rect";
        item["row0"] = min_row;
        item["row1"] = max_row;
        item["col0"] = min_col;
        item["col1"] = max_col;
        item["color"] = color;
        overlays.push_back(item);
    };

    if (room_parking_debug)
    {
        for (int region = 0; region < static_cast<int>(room_region_idle_parking_cells.size()); region++)
        {
            const auto& cells = room_region_idle_parking_cells[region];
            const int show_count = std::min<int>(12, cells.size());
            for (int i = 0; i < show_count; i++)
            {
                const int loc = cells[i];
                if (env == nullptr || env->cols <= 0)
                {
                    continue;
                }
                const int row = loc / env->cols;
                const int col = loc % env->cols;
                add_rect("room parking r" + std::to_string(region), row, row, col, col, "#27AE60");
            }
        }
        return overlays;
    }

    add_rect("room C top vote buffer", ROOM_C_DOOR_ROW - ROOM_C_VOTE_BUFFER_ROW_RADIUS, ROOM_C_DOOR_ROW - 1,
             0, ROOM_C_VOTE_BUFFER_COL_MAX, "#2F80ED");
    add_rect("room C bottom vote buffer", ROOM_C_DOOR_ROW + 1, ROOM_C_DOOR_ROW + ROOM_C_VOTE_BUFFER_ROW_RADIUS,
             0, ROOM_C_VOTE_BUFFER_COL_MAX, "#F2994A");
    add_rect("room C top control buffer", ROOM_C_DOOR_ROW - ROOM_C_CONTROL_BUFFER_ROW_RADIUS, ROOM_C_DOOR_ROW - 1,
             0, ROOM_C_CONTROL_BUFFER_COL_MAX, "#1B5EAA");
    add_rect("room C bottom control buffer", ROOM_C_DOOR_ROW + 1, ROOM_C_DOOR_ROW + ROOM_C_CONTROL_BUFFER_ROW_RADIUS,
             0, ROOM_C_CONTROL_BUFFER_COL_MAX, "#C86416");
    add_rect("room C door", ROOM_C_DOOR_ROW, ROOM_C_DOOR_ROW,
             ROOM_C_DOOR_COL, ROOM_C_DOOR_COL, "#EB5757");
    if (ENABLE_ROOM_A_TIDAL_PRIORITY)
    {
        add_rect("room A left vote buffer", ROOM_A_BUFFER_MIN_ROW,
                 ROOM_A_DOOR_ROW + ROOM_A_VOTE_BUFFER_ROW_RADIUS,
                 ROOM_A_DOOR_COL - ROOM_A_VOTE_BUFFER_COL_RADIUS, ROOM_A_DOOR_COL - 1, "#2F80ED");
        add_rect("room A right vote buffer", ROOM_A_BUFFER_MIN_ROW,
                 ROOM_A_DOOR_ROW + ROOM_A_VOTE_BUFFER_ROW_RADIUS,
                 ROOM_A_DOOR_COL + 1, ROOM_A_DOOR_COL + ROOM_A_VOTE_BUFFER_COL_RADIUS, "#F2994A");
        add_rect("room A left control buffer", ROOM_A_BUFFER_MIN_ROW,
                 ROOM_A_DOOR_ROW + ROOM_A_CONTROL_BUFFER_ROW_RADIUS,
                 ROOM_A_DOOR_COL - ROOM_A_CONTROL_BUFFER_COL_RADIUS, ROOM_A_DOOR_COL - 1, "#1B5EAA");
        add_rect("room A right control buffer", ROOM_A_BUFFER_MIN_ROW,
                 ROOM_A_DOOR_ROW + ROOM_A_CONTROL_BUFFER_ROW_RADIUS,
                 ROOM_A_DOOR_COL + 1, ROOM_A_DOOR_COL + ROOM_A_CONTROL_BUFFER_COL_RADIUS, "#C86416");
        add_rect("room A door", ROOM_A_DOOR_ROW, ROOM_A_DOOR_ROW,
                 ROOM_A_DOOR_COL, ROOM_A_DOOR_COL, "#EB5757");
    }
    return overlays;
}

nlohmann::ordered_json MAPFPlanner::debug_directions_to_json(int requested_ticks_to_write) const
{
    nlohmann::ordered_json markers = nlohmann::ordered_json::array();
    if (path_planning_method != "room_c_tfo_periodic_vote_tidal_priority" &&
        path_planning_method != "room_c_tfo_down_priority" &&
        path_planning_method != "room_c_tfo_fixed_tidal_priority" &&
        path_planning_method != "room_c_pure_pibt_down_priority")
    {
        return markers;
    }

    int ticks_to_write = static_cast<int>(room_c_direction_debug_by_timestep.size());
    if (requested_ticks_to_write > ticks_to_write)
    {
        ticks_to_write = requested_ticks_to_write;
    }
    if (env != nullptr)
    {
        ticks_to_write = std::max(ticks_to_write, env->curr_timestep + 1);
    }

    nlohmann::ordered_json marker;
    marker["name"] = "room C allowed direction";
    marker["row"] = ROOM_C_DOOR_ROW;
    marker["col"] = ROOM_C_DOOR_COL;
    nlohmann::ordered_json directions = nlohmann::ordered_json::array();
    nlohmann::ordered_json down_votes = nlohmann::ordered_json::array();
    nlohmann::ordered_json up_votes = nlohmann::ordered_json::array();
    nlohmann::ordered_json agent_votes = nlohmann::ordered_json::array();
    nlohmann::ordered_json agent_vote_locs = nlohmann::ordered_json::array();
    int last_direction = 0;
    int last_down_votes = 0;
    int last_up_votes = 0;
    std::vector<int> last_agent_votes(env == nullptr ? 0 : env->num_of_agents, 9);
    std::vector<int> last_agent_vote_locs(env == nullptr ? 0 : env->num_of_agents, -1);
    for (int tick = 0; tick < ticks_to_write; tick++)
    {
        if (tick < static_cast<int>(room_c_direction_debug_by_timestep.size()))
        {
            last_direction = room_c_direction_debug_by_timestep[tick];
        }
        if (tick < static_cast<int>(room_c_down_vote_debug_by_timestep.size()))
        {
            last_down_votes = room_c_down_vote_debug_by_timestep[tick];
        }
        if (tick < static_cast<int>(room_c_up_vote_debug_by_timestep.size()))
        {
            last_up_votes = room_c_up_vote_debug_by_timestep[tick];
        }
        if (tick < static_cast<int>(room_c_agent_vote_debug_by_timestep.size()) &&
            !room_c_agent_vote_debug_by_timestep[tick].empty())
        {
            last_agent_votes = room_c_agent_vote_debug_by_timestep[tick];
        }
        if (tick < static_cast<int>(room_c_agent_vote_loc_debug_by_timestep.size()) &&
            !room_c_agent_vote_loc_debug_by_timestep[tick].empty())
        {
            last_agent_vote_locs = room_c_agent_vote_loc_debug_by_timestep[tick];
        }
        directions.push_back(last_direction);
        down_votes.push_back(last_down_votes);
        up_votes.push_back(last_up_votes);
        agent_votes.push_back(last_agent_votes);
        agent_vote_locs.push_back(last_agent_vote_locs);
    }
    marker["directions"] = directions;
    marker["downVotes"] = down_votes;
    marker["upVotes"] = up_votes;
    marker["agentVotes"] = agent_votes;
    marker["agentVoteLocs"] = agent_vote_locs;
    marker["axis"] = "vertical";
    marker["positiveLabel"] = "down";
    marker["negativeLabel"] = "up";
    markers.push_back(marker);

    if (ENABLE_ROOM_A_TIDAL_PRIORITY)
    {
        nlohmann::ordered_json marker_a;
        marker_a["name"] = "room A allowed direction";
        marker_a["row"] = ROOM_A_DOOR_ROW;
        marker_a["col"] = ROOM_A_DOOR_COL;
        marker_a["axis"] = "horizontal";
        marker_a["positiveLabel"] = "right";
        marker_a["negativeLabel"] = "left";
        nlohmann::ordered_json directions_a = nlohmann::ordered_json::array();
        nlohmann::ordered_json right_votes = nlohmann::ordered_json::array();
        nlohmann::ordered_json left_votes = nlohmann::ordered_json::array();
        nlohmann::ordered_json agent_votes_a = nlohmann::ordered_json::array();
        nlohmann::ordered_json agent_vote_locs_a = nlohmann::ordered_json::array();
        int last_direction_a = 0;
        int last_right_votes = 0;
        int last_left_votes = 0;
        std::vector<int> last_agent_votes_a(env == nullptr ? 0 : env->num_of_agents, 9);
        std::vector<int> last_agent_vote_locs_a(env == nullptr ? 0 : env->num_of_agents, -1);
        for (int tick = 0; tick < ticks_to_write; tick++)
        {
            if (tick < static_cast<int>(room_a_direction_debug_by_timestep.size()))
            {
                last_direction_a = room_a_direction_debug_by_timestep[tick];
            }
            if (tick < static_cast<int>(room_a_right_vote_debug_by_timestep.size()))
            {
                last_right_votes = room_a_right_vote_debug_by_timestep[tick];
            }
            if (tick < static_cast<int>(room_a_left_vote_debug_by_timestep.size()))
            {
                last_left_votes = room_a_left_vote_debug_by_timestep[tick];
            }
            if (tick < static_cast<int>(room_a_agent_vote_debug_by_timestep.size()) &&
                !room_a_agent_vote_debug_by_timestep[tick].empty())
            {
                last_agent_votes_a = room_a_agent_vote_debug_by_timestep[tick];
            }
            if (tick < static_cast<int>(room_a_agent_vote_loc_debug_by_timestep.size()) &&
                !room_a_agent_vote_loc_debug_by_timestep[tick].empty())
            {
                last_agent_vote_locs_a = room_a_agent_vote_loc_debug_by_timestep[tick];
            }
            directions_a.push_back(last_direction_a);
            right_votes.push_back(last_right_votes);
            left_votes.push_back(last_left_votes);
            agent_votes_a.push_back(last_agent_votes_a);
            agent_vote_locs_a.push_back(last_agent_vote_locs_a);
        }
        marker_a["directions"] = directions_a;
        marker_a["downVotes"] = right_votes;
        marker_a["upVotes"] = left_votes;
        marker_a["agentVotes"] = agent_votes_a;
        marker_a["agentVoteLocs"] = agent_vote_locs_a;
        markers.push_back(marker_a);
    }
    return markers;
}

void MAPFPlanner::append_actions_and_rollout_states_for_my_plan(std::vector<std::vector<Action>>& actions,
                                                                const std::vector<Action>& one_step_actions)
{
    for (int aid = 0; aid < env->num_of_agents; aid++)
    {
        actions[aid].push_back(one_step_actions[aid]);
    }

    std::vector<State> rolled_states(env->num_of_agents);
    for (int aid = 0; aid < env->num_of_agents; aid++)
    {
        rolled_states[aid] = rollout_next_state_for_my_plan(env->start_states[aid], one_step_actions[aid]);
    }
    env->start_states = rolled_states;
    env->curr_timestep += 1;
}

void MAPFPlanner::my_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
    {
        return;
    }

    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
    {
        return;
    }

    const auto episode_start = std::chrono::steady_clock::now();
    const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));
    int pibt_time = DefaultPlanner::PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100;
    if (pibt_time <= 0)
    {
        pibt_time = 1;
    }
    const int flow_budget_ms = std::max(0, time_limit - std::max(DefaultPlanner::MIN_PIBT_TIME, pibt_time * num_steps) - DefaultPlanner::TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
    TimePoint flow_end_time = episode_start + std::chrono::milliseconds(flow_budget_ms);

    std::vector<double> local_priority = priorities;

    const std::vector<State> original_states = env->start_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DefaultPlanner::DCR> original_decided = decided;

    decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));

    initialize_dummy_goals_if_needed_for_my_plan();
    setup_multistep_episode_state_for_my_plan(flow_end_time, local_priority);
    update_guide_paths_once_for_my_plan(flow_end_time);

    priorities = local_priority;

    for (int step = 0; step < num_steps; step++)
    {
        if (std::chrono::steady_clock::now() >= episode_deadline)
        {
            break;
        }
        std::vector<Action> one_step_actions;
        if (step > 0)
        {
            refresh_multistep_step_state_for_my_plan(local_priority);
        }
        run_multistep_pibt_once_for_my_plan(local_priority, one_step_actions);
        append_actions_and_rollout_states_for_my_plan(actions, one_step_actions);
    }

    env->start_states = original_states;
    env->curr_timestep = original_timestep;
    decided = original_decided;
}

void MAPFPlanner::pure_pibt_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
    {
        return;
    }

    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
    {
        return;
    }

    const auto episode_start = std::chrono::steady_clock::now();
    const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));

    std::vector<double> local_priority = priorities;

    const std::vector<State> original_states = env->start_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DefaultPlanner::DCR> original_decided = decided;

    decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));

    initialize_dummy_goals_if_needed_for_my_plan();
    setup_multistep_episode_state_for_my_plan(episode_deadline, local_priority);

    // Pure PIBT baseline: no guide-path update and no Frank-Wolfe/TFO flow optimization.
    // PIBT ranks candidate moves directly by the current task heuristic in DefaultPlanner::get_gp_h().
    priorities = local_priority;

    for (int step = 0; step < num_steps; step++)
    {
        if (std::chrono::steady_clock::now() >= episode_deadline)
        {
            break;
        }
        std::vector<Action> one_step_actions;
        if (step > 0)
        {
            refresh_multistep_step_state_for_my_plan(local_priority);
        }
        run_multistep_pibt_once_for_my_plan(local_priority, one_step_actions);
        append_actions_and_rollout_states_for_my_plan(actions, one_step_actions);
    }

    env->start_states = original_states;
    env->curr_timestep = original_timestep;
    decided = original_decided;
}

void MAPFPlanner::single_lane_left_priority_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
    {
        return;
    }

    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
    {
        return;
    }

    const auto episode_start = std::chrono::steady_clock::now();
    const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));
    std::vector<double> local_priority = priorities;

    const std::vector<State> original_states = env->start_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DefaultPlanner::DCR> original_decided = decided;

    decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));

    initialize_dummy_goals_if_needed_for_my_plan();
    setup_multistep_episode_state_for_my_plan(episode_deadline, local_priority);

    priorities = local_priority;

    for (int step = 0; step < num_steps; step++)
    {
        if (std::chrono::steady_clock::now() >= episode_deadline)
        {
            break;
        }
        std::vector<Action> one_step_actions;
        if (step > 0)
        {
            refresh_multistep_step_state_for_my_plan(local_priority);
        }
        run_single_lane_left_priority_pibt_once(local_priority, one_step_actions);
        append_actions_and_rollout_states_for_my_plan(actions, one_step_actions);
    }

    env->start_states = original_states;
    env->curr_timestep = original_timestep;
    decided = original_decided;
}

void MAPFPlanner::room_door_left_priority_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
    {
        return;
    }

    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
    {
        return;
    }

    const auto episode_start = std::chrono::steady_clock::now();
    const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));
    std::vector<double> local_priority = priorities;

    const std::vector<State> original_states = env->start_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DefaultPlanner::DCR> original_decided = decided;

    decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));

    initialize_dummy_goals_if_needed_for_my_plan();
    setup_multistep_episode_state_for_my_plan(episode_deadline, local_priority);

    priorities = local_priority;

    for (int step = 0; step < num_steps; step++)
    {
        if (std::chrono::steady_clock::now() >= episode_deadline)
        {
            break;
        }
        std::vector<Action> one_step_actions;
        if (step > 0)
        {
            refresh_multistep_step_state_for_my_plan(local_priority);
        }
        run_room_door_left_priority_pibt_once(local_priority, one_step_actions);
        append_actions_and_rollout_states_for_my_plan(actions, one_step_actions);
    }

    env->start_states = original_states;
    env->curr_timestep = original_timestep;
    decided = original_decided;
}

void MAPFPlanner::room_door_down_priority_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
    {
        return;
    }

    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
    {
        return;
    }

    const auto episode_start = std::chrono::steady_clock::now();
    const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));
    std::vector<double> local_priority = priorities;

    const std::vector<State> original_states = env->start_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DefaultPlanner::DCR> original_decided = decided;

    decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));

    initialize_dummy_goals_if_needed_for_my_plan();
    setup_multistep_episode_state_for_my_plan(episode_deadline, local_priority);

    priorities = local_priority;

    for (int step = 0; step < num_steps; step++)
    {
        if (std::chrono::steady_clock::now() >= episode_deadline)
        {
            break;
        }
        std::vector<Action> one_step_actions;
        if (step > 0)
        {
            refresh_multistep_step_state_for_my_plan(local_priority);
        }
        run_room_door_down_priority_pibt_once(local_priority, one_step_actions);
        append_actions_and_rollout_states_for_my_plan(actions, one_step_actions);
    }

    env->start_states = original_states;
    env->curr_timestep = original_timestep;
    decided = original_decided;
}

void MAPFPlanner::room_c_tfo_periodic_vote_tidal_priority_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
    {
        return;
    }

    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
    {
        return;
    }

    const auto episode_start = std::chrono::steady_clock::now();
    const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));
    int pibt_time = DefaultPlanner::PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100;
    if (pibt_time <= 0)
    {
        pibt_time = 1;
    }
    const int flow_budget_ms = std::max(0, time_limit - std::max(DefaultPlanner::MIN_PIBT_TIME, pibt_time * num_steps) - DefaultPlanner::TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
    TimePoint flow_end_time = episode_start + std::chrono::milliseconds(flow_budget_ms);

    std::vector<double> local_priority = priorities;

    const std::vector<State> original_states = env->start_states;
    const int original_curr_timestep = env->curr_timestep;
    const int original_system_timestep = env->system_timestep;
    const int original_timestep = debug_planner_timestep(env, -1);
    const std::vector<DefaultPlanner::DCR> original_decided = decided;

    decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));

    initialize_dummy_goals_if_needed_for_my_plan();
    setup_multistep_episode_state_for_my_plan(flow_end_time, local_priority);
    update_guide_paths_once_for_my_plan(flow_end_time);

    priorities = local_priority;

    for (int step = 0; step < num_steps; step++)
    {
        if (std::chrono::steady_clock::now() >= episode_deadline)
        {
            break;
        }
        std::vector<Action> one_step_actions;
        if (step > 0)
        {
            refresh_multistep_step_state_for_my_plan(local_priority);
        }
        env->system_timestep = original_timestep + step;
        pibt_priority_debug_timestep_override = original_timestep + step;
        run_room_c_periodic_vote_tidal_priority_pibt_once(local_priority, one_step_actions);
        append_actions_and_rollout_states_for_my_plan(actions, one_step_actions);
    }
    pibt_priority_debug_timestep_override = -1;

    env->start_states = original_states;
    env->curr_timestep = original_curr_timestep;
    env->system_timestep = original_system_timestep;
    decided = original_decided;
}

void MAPFPlanner::room_c_pure_pibt_down_priority_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
    {
        return;
    }

    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
    {
        return;
    }

    const auto episode_start = std::chrono::steady_clock::now();
    const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));

    std::vector<double> local_priority = priorities;

    const std::vector<State> original_states = env->start_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DefaultPlanner::DCR> original_decided = decided;

    decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));

    initialize_dummy_goals_if_needed_for_my_plan();
    setup_multistep_episode_state_for_my_plan(episode_deadline, local_priority);

    priorities = local_priority;

    for (int step = 0; step < num_steps; step++)
    {
        if (std::chrono::steady_clock::now() >= episode_deadline)
        {
            break;
        }
        std::vector<Action> one_step_actions;
        if (step > 0)
        {
            refresh_multistep_step_state_for_my_plan(local_priority);
        }
        pibt_priority_debug_timestep_override = original_timestep + step;
        run_room_c_periodic_vote_tidal_priority_pibt_once(local_priority, one_step_actions);
        append_actions_and_rollout_states_for_my_plan(actions, one_step_actions);
    }
    pibt_priority_debug_timestep_override = -1;

    env->start_states = original_states;
    env->curr_timestep = original_timestep;
    decided = original_decided;
}

void MAPFPlanner::kei18_lacam0_config_search_plan(int time_limit,
                                                   std::vector<std::vector<Action>>& actions,
                                                   int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
    {
        return;
    }

    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
    {
        return;
    }

    const auto episode_start = std::chrono::steady_clock::now();
    const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));

    const std::vector<State> original_states = env->start_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DefaultPlanner::DCR> original_decided = decided;
    const std::vector<int> original_decision = decision;
    const std::vector<State> original_prev_states = prev_states;
    const std::vector<State> original_next_states = next_states;
    const std::vector<int> original_prev_decision = prev_decision;
    const std::vector<bool> original_occupied = occupied;
    const std::vector<bool> original_checked = checked;
    const std::vector<int> original_ids = ids;
    const std::vector<double> original_priorities = priorities;

    initialize_dummy_goals_if_needed_for_my_plan();

    std::vector<double> root_priority = priorities;
    decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));

    struct Kei18LaCAM0ConfigNode
    {
        std::vector<State> states;
        std::vector<DefaultPlanner::DCR> decided_state;
        std::vector<double> priority;
        std::vector<std::vector<Action>> action_prefix;
        int depth = 0;
        double g = 0.0;
        double h = 0.0;
        double f = 0.0;
    };

    auto evaluate_config = [&](const std::vector<State>& states) -> double
    {
        double total = 0.0;
        for (int aid = 0; aid < env->num_of_agents; aid++)
        {
            int target = -1;
            if (!env->goal_locations[aid].empty())
            {
                target = env->goal_locations[aid].front().first;
            }
            else if (aid < static_cast<int>(dummy_goals.size()))
            {
                target = dummy_goals[aid];
            }

            if (target >= 0 && states[aid].location >= 0)
            {
                total += DefaultPlanner::get_h(env, states[aid].location, target);
            }
        }
        return total;
    };

    auto rollout_actions_from_states = [&](const std::vector<State>& states,
                                           const std::vector<Action>& one_step_actions)
    {
        std::vector<State> rolled(states.size());
        for (int aid = 0; aid < static_cast<int>(states.size()); aid++)
        {
            rolled[aid] = rollout_next_state_for_my_plan(states[aid], one_step_actions[aid]);
        }
        return rolled;
    };

    auto append_action_prefix = [&](const std::vector<std::vector<Action>>& prefix,
                                    const std::vector<Action>& one_step_actions)
    {
        std::vector<std::vector<Action>> next_prefix = prefix;
        if (next_prefix.empty())
        {
            next_prefix.resize(env->num_of_agents);
        }
        for (int aid = 0; aid < env->num_of_agents; aid++)
        {
            next_prefix[aid].push_back(one_step_actions[aid]);
        }
        return next_prefix;
    };

    auto generate_child = [&](const Kei18LaCAM0ConfigNode& node,
                              int branch_id,
                              Kei18LaCAM0ConfigNode& child) -> bool
    {
        if (std::chrono::steady_clock::now() >= episode_deadline)
        {
            return false;
        }

        env->start_states = node.states;
        env->curr_timestep = original_timestep + node.depth;
        decided = node.decided_state;
        std::fill(decision.begin(), decision.end(), -1);

        std::vector<double> local_priority = node.priority;
        if (branch_id > 0)
        {
            // Kei18/LaCAM-inspired config search only: perturb priority to explore
            // alternate configurations while still using the local rotation-aware PIBT.
            std::mt19937 branch_rng(static_cast<unsigned int>(
                7919 * (branch_id + 1) + 104729 * (node.depth + 1) + env->curr_timestep));
            std::uniform_real_distribution<double> noise(-0.35, 0.35);
            for (double& value : local_priority)
            {
                value += noise(branch_rng);
            }
            std::shuffle(ids.begin(), ids.end(), branch_rng);
        }

        if (node.depth == 0)
        {
            setup_multistep_episode_state_for_my_plan(episode_deadline, local_priority);
        }
        else
        {
            refresh_multistep_step_state_for_my_plan(local_priority);
        }

        std::vector<Action> one_step_actions;
        const unsigned int old_rand_seed = static_cast<unsigned int>(env->curr_timestep + 1);
        srand(old_rand_seed + static_cast<unsigned int>(branch_id * 1009));
        run_multistep_pibt_once_for_my_plan(local_priority, one_step_actions);

        if (one_step_actions.size() != static_cast<size_t>(env->num_of_agents))
        {
            return false;
        }

        child.states = rollout_actions_from_states(node.states, one_step_actions);
        child.decided_state = decided;
        child.priority = local_priority;
        child.action_prefix = append_action_prefix(node.action_prefix, one_step_actions);
        child.depth = node.depth + 1;
        child.g = node.g + 1.0;
        child.h = evaluate_config(child.states);
        child.f = child.g + child.h;
        return true;
    };

    Kei18LaCAM0ConfigNode root;
    root.states = original_states;
    root.decided_state.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));
    root.priority = root_priority;
    root.action_prefix.resize(env->num_of_agents);
    root.h = evaluate_config(root.states);
    root.f = root.h;

    std::vector<Kei18LaCAM0ConfigNode> beam;
    beam.push_back(root);
    Kei18LaCAM0ConfigNode best = root;

    const int beam_width = 4;
    const int branch_count = 4;

    for (int depth = 0; depth < num_steps; depth++)
    {
        if (std::chrono::steady_clock::now() >= episode_deadline)
        {
            break;
        }

        std::vector<Kei18LaCAM0ConfigNode> candidates;
        for (const Kei18LaCAM0ConfigNode& node : beam)
        {
            for (int branch = 0; branch < branch_count; branch++)
            {
                Kei18LaCAM0ConfigNode child;
                if (generate_child(node, branch, child))
                {
                    candidates.push_back(std::move(child));
                }
                if (std::chrono::steady_clock::now() >= episode_deadline)
                {
                    break;
                }
            }
            if (std::chrono::steady_clock::now() >= episode_deadline)
            {
                break;
            }
        }

        if (candidates.empty())
        {
            break;
        }

        std::sort(candidates.begin(), candidates.end(),
                  [](const Kei18LaCAM0ConfigNode& a, const Kei18LaCAM0ConfigNode& b)
                  {
                      if (a.f != b.f) return a.f < b.f;
                      if (a.h != b.h) return a.h < b.h;
                      return a.depth > b.depth;
                  });

        if (best.depth == 0 ||
            candidates.front().h < best.h ||
            (candidates.front().h == best.h && candidates.front().depth > best.depth))
        {
            best = candidates.front();
        }

        if (static_cast<int>(candidates.size()) > beam_width)
        {
            candidates.resize(beam_width);
        }
        beam = std::move(candidates);
    }

    if (best.depth == 0)
    {
        env->start_states = original_states;
        env->curr_timestep = original_timestep;
        decided = original_decided;
        decision = original_decision;
        prev_states = original_prev_states;
        next_states = original_next_states;
        prev_decision = original_prev_decision;
        occupied = original_occupied;
        checked = original_checked;
        ids = original_ids;
        priorities = original_priorities;
        pure_pibt_plan(time_limit, actions, num_steps);
        return;
    }

    actions = best.action_prefix;
    priorities = best.priority;

    env->start_states = original_states;
    env->curr_timestep = original_timestep;
    decided = original_decided;
    decision = original_decision;
    prev_states = original_prev_states;
    next_states = original_next_states;
    prev_decision = original_prev_decision;
    occupied = original_occupied;
    checked = original_checked;
    ids = original_ids;
    if (actions.empty())
    {
        priorities = original_priorities;
    }
}
