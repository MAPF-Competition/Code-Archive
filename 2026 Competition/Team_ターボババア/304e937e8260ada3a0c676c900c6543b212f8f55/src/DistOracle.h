#pragma once
// Unified distance oracle for the scheduler.
//
// Small maps (rows*cols <= 90000): delegates to DefaultPlanner::get_h, i.e.
// the exact lazily-expanded BFS tables the default scheduler already uses
// (this also warms the default planner's shared tables).
//
// Large maps (orz, iron): the default get_h degrades to Manhattan distance,
// which is grossly wrong on game maps full of walls. Here we build an ALT
// (A*, Landmarks, Triangle inequality) oracle in initialize(): K landmarks
// chosen by farthest-point sampling over free cells, one BFS table each, and
// dist(a,b) = max(manhattan(a,b), max_k |d_k[a] - d_k[b]|)
// — an admissible lower bound that is near-exact along corridors.

#include "SharedEnv.h"

namespace DistOracle {

// builds landmark tables on large maps; no-op on small maps
void initialize(SharedEnvironment* env, int num_landmarks = 64);

// admissible distance estimate between two free cells
int dist(SharedEnvironment* env, int from, int to);

}
