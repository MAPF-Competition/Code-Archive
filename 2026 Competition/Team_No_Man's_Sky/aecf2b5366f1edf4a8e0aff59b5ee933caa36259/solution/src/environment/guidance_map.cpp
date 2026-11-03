#include <environment/guidance_map.hpp>

#include <utils/assert.hpp>

#include <fstream>
#include <string>


namespace straple {

void GuidanceMap::load_guidance_file(const Map &map, const char *path) {
    std::ifstream input(path);
    ASSERT(input.is_open(), 218, std::string("GuidanceMap: cannot open ") + path);
    input >> *this;
    ASSERT(get_rows() == map.get_rows() && get_cols() == map.get_cols(), 219, std::string("GuidanceMap: file dimensions mismatch map for ") + path);
}

void GuidanceMap::set_city(const Map &map) {
}

void GuidanceMap::set_game(const Map &map) {
}

void GuidanceMap::set_warehouse(const Map &map) {
}

void GuidanceMap::set_simple(const Map &map) {
}

void GuidanceMap::set_room(const Map &map) {
    load_guidance_file(map, "solution/guidance_graphs/guidance_map_room.txt");
}

void GuidanceMap::set_maze(const Map &map) {
    load_guidance_file(map, "solution/guidance_graphs/guidance_map_maze.txt");
}

void GuidanceMap::set_iron_harvest(const Map &map) {
}

GuidanceMap::GuidanceMap(MapType type, const Map &map)
    : desired(map.get_rows(), std::string(map.get_cols(), '.')) {

    if (type == MapType::CITY) {
        set_city(map);
    } else if (type == MapType::GAME) {
        set_game(map);
    } else if (type == MapType::WAREHOUSE) {
        set_warehouse(map);
    } else if (type == MapType::SIMPLE) {
        set_simple(map);
    } else if (type == MapType::ROOM) {
        set_room(map);
    } else if (type == MapType::MAZE) {
        set_maze(map);
    } else if (type == MapType::IRON_HARVEST) {
        set_iron_harvest(map);
    } else {
        FAILED_ASSERT(217, "undefined map");
    }

    for (uint32_t x = 0; x < map.get_rows(); x++) {
        for (uint32_t y = 0; y < map.get_cols(); y++) {
            if (!map.is_free(x * map.get_cols() + y + 1)) {
                ASSERT(desired[x][y] == '.' || desired[x][y] == '@', 223, "failed to set @");
                desired[x][y] = '@';
            }
        }
    }
}

uint32_t GuidanceMap::get_rows() const {
    return desired.size();
}

uint32_t GuidanceMap::get_cols() const {
    ASSERT(!desired.empty(), 224, "empty");
    return desired.back().size();
}

char GuidanceMap::get(uint32_t x, uint32_t y) const {
    ASSERT(x < desired.size(), 225, "invalid x");
    ASSERT(y < desired[x].size(), 226, "invalid y");
    return desired[x][y];
}

std::ostream &operator<<(std::ostream &output, const GuidanceMap &map) {
    output << map.desired.size() << ' ' << map.desired.back().size() << '\n';
    for (const auto &row: map.desired) {
        output << row << '\n';
    }
    return output;
}

std::istream &operator>>(std::istream &input, GuidanceMap &map) {
    uint32_t rows, cols;
    input >> rows >> cols;
    map.desired.resize(rows);
    for (auto &row: map.desired) {
        input >> row;
        ASSERT(row.size() == cols, 227, "invalid sizes");
    }
    return input;
}

} // namespace straple
