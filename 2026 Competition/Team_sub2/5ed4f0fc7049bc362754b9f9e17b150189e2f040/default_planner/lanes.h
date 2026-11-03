// Static per-cell lane scores — Session 5 map-specific preprocessing.
//
// Loaded at planner initialise() from default_planner/lane_data/*.lanes
// files generated offline by utils/lane_analysis/compute_lanes.py.
//
// The score reflects how many sampled random-pair shortest paths pass
// through each cell. High-score cells are natural highways in the map's
// topology. PIBT uses the score as a tertiary tiebreak after h-value
// and forward-direction preference — agents are biased onto highways
// when h is otherwise tied.

#ifndef LANES_H
#define LANES_H

#include <cstdint>
#include <string>
#include <vector>

#include "SharedEnv.h"

namespace DefaultPlanner {
namespace lanes {

// Load the lane data file matching env->map_name from
// default_planner/lane_data/. Idempotent. If no file exists, lane scores
// are all zero and the tiebreak is a no-op.
void load_for_map(const SharedEnvironment* env);

// Returns lane score for the given cell index, or 0 if no data loaded
// for the current map.
int score(int cell);

// True iff lane data is available for the current map.
bool available();

// Direction codes — match what utils/lane_analysis/assign_directions.py emits.
constexpr int DIR_NONE  = 0;
constexpr int DIR_EAST  = 1;
constexpr int DIR_SOUTH = 2;
constexpr int DIR_WEST  = 3;
constexpr int DIR_NORTH = 4;

// Returns the preferred travel direction for a cell, or DIR_NONE if
// either no direction data is loaded or the cell has no preferred
// direction.
int preferred_dir(int cell);

// True iff direction data is available for the current map.
bool dirs_available();

}  // namespace lanes
}  // namespace DefaultPlanner

#endif  // LANES_H
