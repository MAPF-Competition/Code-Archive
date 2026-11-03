#pragma once

enum class MapType {
    RANDOM,
    GAME,
    CITY,
    WAREHOUSE,
    SORTATION,
    NONE,
};

MapType &get_map_type();
