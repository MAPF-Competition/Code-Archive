#pragma once

#include <array>
#include <vector>

#include "SharedEnv.h"
#include "TrajLNS.h"

namespace DefaultPlanner {

std::vector<Action> run_maze_epibt_step(SharedEnvironment* env,
                                        TrajLNS& lns,
                                        const std::vector<double>& local_priority,
                                        int max_depth,
                                        const TimePoint& deadline);

} // namespace DefaultPlanner
