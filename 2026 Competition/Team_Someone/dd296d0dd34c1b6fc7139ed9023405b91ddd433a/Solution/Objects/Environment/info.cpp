#include <Objects/Environment/info.hpp>

MapType &get_map_type() {
    static MapType type = MapType::NONE;
    return type;
}
