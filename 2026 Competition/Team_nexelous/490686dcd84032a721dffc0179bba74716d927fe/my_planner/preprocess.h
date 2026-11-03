#ifndef PREPROCESS_H
#define PREPROCESS_H

#include "Types.h"
#include "SharedEnv.h"
#include "heuristics.h"
#include <vector>

namespace Preprocess {

// Initialize the distance table via BFS from every free cell.
// Uses up to `time_limit` milliseconds of preprocessing time.
void init_distance_table(int time_limit, SharedEnvironment* env);

// O(1) lookup: shortest-path distance between any two traversable cells.
// Falls back to DefaultPlanner::get_h if the table wasn't initialized.
int get_distance(SharedEnvironment* env, int src, int dst);

} // namespace Preprocess

#endif
