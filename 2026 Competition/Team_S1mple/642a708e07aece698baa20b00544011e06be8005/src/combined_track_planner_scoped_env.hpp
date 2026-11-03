#pragma once

#include <string>

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {

bool env_scoped_flag_enabled(
    const SharedEnvironment& env,
    const std::string& suffix,
    bool default_value);
bool env_scoped_override_int(
    const SharedEnvironment& env,
    const std::string& suffix,
    int& value);
bool room_windowed_primary_subset_repair_enabled(const SharedEnvironment& env);

}  // namespace CombinedTrackPlanner
