#pragma once

#include <Objects/Basic/time.hpp>

#include <ActionModel.h>
#include <SharedEnv.h>

#include <vector>

class EPlanner {
    SharedEnvironment *env;

public:
    explicit EPlanner(SharedEnvironment *env);

    EPlanner();

    // 2026 multi-step planning: runs the PIBTS portfolio until end_time and
    // returns, for every robot, the first num_steps actions of its chosen
    // operation (num_steps clamped to the operation depth, at most 5).
    std::vector<std::vector<Action>> plan(TimePoint end_time, uint32_t num_steps);
};
