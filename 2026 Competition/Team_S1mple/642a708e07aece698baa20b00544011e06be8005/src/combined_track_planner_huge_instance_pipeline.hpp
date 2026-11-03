#pragma once

#include "combined_track_planner_internal.hpp"

bool try_plan_huge_instance_bounded(
    SharedEnvironment& env,
    int min_plan_steps,
    Plan& plan);
