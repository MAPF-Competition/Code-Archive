#pragma once

#include "SharedEnv.h"

namespace DefaultPlanner {

enum class MapKind
{
    Warehouse,
    Maze,
    Room,
    Iron,
    City,
    Game,
    Random,
    General
};

MapKind classify_map(const SharedEnvironment* env);

bool is_maze_map(const SharedEnvironment* env);

bool is_city_map(const SharedEnvironment* env);

bool is_room_map(const SharedEnvironment* env);

bool is_warehouse_map(const SharedEnvironment* env);

bool is_iron_map(const SharedEnvironment* env);

bool is_orz_map(const SharedEnvironment* env);

bool use_current_lorr26_runtime(const SharedEnvironment* env);

bool is_map_enabled_for_evaluation(const SharedEnvironment* env);

} // namespace DefaultPlanner
