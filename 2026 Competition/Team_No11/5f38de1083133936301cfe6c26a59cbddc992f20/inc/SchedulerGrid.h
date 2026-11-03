#pragma once

#include "SharedEnv.h"

#include <chrono>
#include <vector>

namespace SchedulerGrid
{
    // Returns 4-connected free-space component labels, or -1 if the deadline
    // cuts the scan. Partial labels must be discarded on failure.
    int label_components(const SharedEnvironment * env, std::vector<int> & component,
                         const std::chrono::steady_clock::time_point & deadline);
}
