#include "map_strategy.h"

#include "evaluation_map_switches.h"

namespace DefaultPlanner {
namespace {

bool has_dimensions(const SharedEnvironment* env, int rows, int cols)
{
    return env->rows == rows && env->cols == cols;
}

bool has_map_name_fragment(const SharedEnvironment* env, const char* fragment)
{
    return env != nullptr && env->map_name.find(fragment) != std::string::npos;
}

bool has_exact_map_name(const SharedEnvironment* env, const char* map_name)
{
    return env != nullptr && env->map_name == map_name;
}

} // namespace

MapKind classify_map(const SharedEnvironment* env)
{
    if (env == nullptr)
        return MapKind::General;

    // Preserve only the exact LORR24 Solution maps here. Current Start-Kit
    // map families are classified afterwards and routed separately.
    if (has_exact_map_name(env, "random-32-32-20.map"))
        return MapKind::Random;
    if (has_exact_map_name(env, "Paris_1_256.map"))
        return MapKind::City;
    if (has_exact_map_name(env, "warehouse_large.map") ||
        has_exact_map_name(env, "sortation_large.map"))
        return MapKind::Warehouse;
    if (has_exact_map_name(env, "brc202d.map"))
        return MapKind::Game;

    if (has_dimensions(env, 32, 32))
        return MapKind::Maze;
    if (has_dimensions(env, 64, 64) && has_map_name_fragment(env, "random"))
        return MapKind::Random;
    if (has_dimensions(env, 64, 64) && has_map_name_fragment(env, "room"))
        return MapKind::Room;
    if (has_dimensions(env, 256, 256))
        return MapKind::City;
    if (has_dimensions(env, 140, 500))
        return MapKind::Warehouse;
    if (has_dimensions(env, 656, 1491))
        return MapKind::Game;
    if (has_dimensions(env, 1912, 1800))
        return MapKind::Iron;

    return MapKind::General;
}

bool is_maze_map(const SharedEnvironment* env)
{
    return classify_map(env) == MapKind::Maze;
}

bool is_city_map(const SharedEnvironment* env)
{
    return classify_map(env) == MapKind::City;
}

bool is_room_map(const SharedEnvironment* env)
{
    return classify_map(env) == MapKind::Room;
}

bool is_warehouse_map(const SharedEnvironment* env)
{
    return classify_map(env) == MapKind::Warehouse;
}

bool is_iron_map(const SharedEnvironment* env)
{
    return classify_map(env) == MapKind::Iron;
}

bool is_orz_map(const SharedEnvironment* env)
{
    return classify_map(env) == MapKind::Game;
}

bool use_current_lorr26_runtime(const SharedEnvironment* env)
{
    if (env == nullptr)
        return false;

    const MapKind kind = classify_map(env);
    return kind != MapKind::General &&
           kind != MapKind::Iron &&
           kind != MapKind::Game;
}

bool is_map_enabled_for_evaluation(const SharedEnvironment* env)
{
    if (RUN_ALL_MAPS)
        return true;

    switch (classify_map(env))
    {
        case MapKind::City:
            return RUN_BOS_MAP != 0;
        case MapKind::Warehouse:
            return RUN_FULFILL_MAP != 0;
        case MapKind::Iron:
            return RUN_IRON_MAP != 0;
        case MapKind::Maze:
            return RUN_MAZE_MAP != 0;
        case MapKind::Game:
            return RUN_ORZ_MAP != 0;
        case MapKind::Random:
            return RUN_RANDOM_MAP != 0;
        case MapKind::Room:
            return RUN_ROOM_MAP != 0;
        case MapKind::General:
        default:
            return RUN_GENERAL_MAP != 0;
    }
}

} // namespace DefaultPlanner
