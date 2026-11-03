#pragma once

#include "SharedEnv.h"

namespace ExecutorHelpers
{

bool is_maze_map(const SharedEnvironment* env);
int default_executor_window_size(const SharedEnvironment* env);
int compact_maze_window_size(const SharedEnvironment* env,
                             const std::vector<std::vector<Action>>& staged_actions);

} // namespace ExecutorHelpers
