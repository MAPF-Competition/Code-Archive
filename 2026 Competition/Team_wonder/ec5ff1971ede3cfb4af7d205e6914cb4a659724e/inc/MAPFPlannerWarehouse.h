// #pragma once

// #include "ActionModel.h"
// #include "Plan.h"
// #include "SharedEnv.h"
// #include "TrajLNS.h"

// #include <map>
// #include <queue>
// #include <random>
// #include <set>
// #include <tuple>
// #include <vector>

// using namespace std;
// using namespace DefaultPlanner;

// class MAPFPlannerWarehouse
// {
// public:
//     explicit MAPFPlannerWarehouse(SharedEnvironment* env): env(env){};

//     void initialize(int preprocess_time_limit);
//     void plan(int time_limit, Plan& plan);

// private:
//     SharedEnvironment* env;

//     // Extra weights for A* cost: extra_weights[loc][direction] = penalty cost
//     vector<vector<int>> extra_weights;
//     // Forbid list per cell: forbids[loc] = list of forbidden directions
//     vector<vector<int>> forbids;
//     // 2D grid representation of the map (0=free, 1=obstacle)
//     vector<vector<int>> grid;

//     // Planner state (same as reference)
//     TrajLNS trajLNS;
//     vector<double> priorities;
//     vector<double> priorities_copy;
//     vector<int> dummy_goals;
//     vector<int> decision;
//     vector<int> prev_decision;
//     vector<State> prev_states;
//     vector<State> next_states;
//     vector<int> ids;
//     vector<DCR> decided;
//     vector<bool> occupied;
//     vector<bool> checked;
//     vector<bool> require_guide_path;
//     vector<int> wait_count;
//     vector<int> last_locations;
//     mt19937 mt1;

//     // Obstacle block structure for contour-based highway
//     struct ObstacleBlock {
//         set<pair<int,int>> content;
//         set<pair<int,int>> contour;
//         set<pair<int,int>> north_contour;
//         set<pair<int,int>> south_contour;
//         set<pair<int,int>> west_contour;
//         set<pair<int,int>> east_contour;
//         map<pair<int,int>, int> point_contour;
//         int contour_rotation = -1;
//     };
//     vector<ObstacleBlock> obstacleBlocks;

//     // Wait statistics
//     vector<int> cell_wait_count;
//     vector<vector<int>> cell_wait_direction_count;

//     // Highway construction helpers
//     void initialize_extra_weights();
//     tuple<int,int,int> find_longest_zeros(const vector<int>& vec);
//     void build_row_column_highway(TimePoint _endtime);
//     void build_row_highway(TimePoint _endtime);
//     void build_column_highway(TimePoint _endtime);
//     void build_partition_highway(TimePoint _endtime);
//     void build_contour_highway_from_center(TimePoint _endtime);
//     void generate_extra_weights_from_forbids(bool _print = false);
//     void print_extra_weights();

//     // Obstacle block analysis
//     void find_obstacle_blocks_with_contours(const vector<vector<int>>& _grid);
//     void sort_obstacle_blocks_by_distance();
//     int are_blocks_overlapping(ObstacleBlock& _block_decided, ObstacleBlock& _block_to_decide);
//     void build_block_highway(const ObstacleBlock& _block);
//     vector<vector<int>> find_connected_blocks();
//     pair<int,int> find_nearest_non_obstacle(int _start_row, int _start_column);
//     void draw_obstacle_block() const;

//     // Initialize TFO (Traffic Flow Optimization) state
//     void initialize_TFO(int preprocess_time_limit);
// };
