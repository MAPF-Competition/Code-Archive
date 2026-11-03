#pragma once

#include <environment/info.hpp>
#include <environment/map.hpp>

#include <string>
#include <vector>


namespace straple {

class GuidanceMap {
    // map[x][y]:
    // @ wall
    // > recommend right
    // < recommend left
    // ^ recommend top
    // v recommend bottom
    // . no recommend
    std::vector<std::string> desired;

    void load_guidance_file(const Map &map, const char *path);

    void set_city(const Map &map);

    void set_game(const Map &map);

    void set_warehouse(const Map &map);

    void set_simple(const Map &map);

    void set_room(const Map &map);

    void set_maze(const Map &map);

    void set_iron_harvest(const Map &map);

public:
    GuidanceMap() = default;

    GuidanceMap(MapType type, const Map &map);

    [[nodiscard]] uint32_t get_rows() const;

    [[nodiscard]] uint32_t get_cols() const;

    [[nodiscard]] char get(uint32_t x, uint32_t y) const;

    friend std::ostream &operator<<(std::ostream &output, const GuidanceMap &map);

    friend std::istream &operator>>(std::istream &input, GuidanceMap &map);
};

} // namespace straple
