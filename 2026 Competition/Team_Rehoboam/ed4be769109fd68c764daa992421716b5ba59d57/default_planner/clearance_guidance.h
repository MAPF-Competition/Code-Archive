#pragma once

#include "SharedEnv.h"

#include <vector>

namespace DefaultPlanner {

// Builds a small static penalty for cells close to walls/obstacles.
// The penalty is intended as a soft guide-path bias, not a hard constraint.
std::vector<int> build_clearance_penalty(const SharedEnvironment* env);

} // namespace DefaultPlanner
