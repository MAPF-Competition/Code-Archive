#pragma once

#include <environment/guidance_map.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/position.hpp>

#include <array>
#include <cstdint>
#include <iostream>
#include <limits>
#include <vector>


namespace straple {

// Sentinel-вес: «действие в этой клетке полностью заблокировано». В .txt-дампе
// сериализуется как символ "x", в graph.cpp при построении графа ребро для
// такого (pos,dir,action) не создаётся (to_node остаётся 0).
constexpr uint32_t BLOCKED_WEIGHT = std::numeric_limits<uint32_t>::max();

class GraphGuidance {
    // weight[pos][dir][action]
    std::vector<std::array<std::array<uint32_t, DIRECTIONS_NUM>, ACTIONS_NUM>> graph;

    uint32_t rows = 0;
    uint32_t cols = 0;

    void set_grid(uint32_t penalty_weight, uint32_t ok_weight, uint32_t row_sections, uint32_t col_sections);

    void set(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint32_t dir, uint32_t action, uint32_t value);

    void add(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint32_t dir, uint32_t action, uint32_t value);

public:
    void set_default();

    void set_grid();

    void set_warehouse();

    void set_game();

    void set_iron();

    void set_city();

    void set_random();

    void set_room();

    void set_maze();

    void set_walls();

    GraphGuidance() = default;

    GraphGuidance(uint32_t rows, uint32_t cols);

    explicit GraphGuidance(const GuidanceMap &gmap);

    // Disptach по MapType:
    //   WAREHOUSE    -> set_warehouse() + set_walls()
    //   GAME         -> set_game()      + set_walls()
    //   CITY         -> set_city()      + set_walls()
    //   IRON_HARVEST -> set_iron()      + set_walls()
    //   RANDOM       -> set_random()    + set_walls()
    //   ROOM/MAZE/SIMPLE -> через GuidanceMap (.txt или нейтральный)
    GraphGuidance(MapType type, const Map &map);

    [[nodiscard]] uint32_t get(const Position &p, uint32_t action) const;

    void set(const Position &p, uint32_t action, uint32_t weight);

    [[nodiscard]] uint32_t get_size() const;

    [[nodiscard]] uint32_t get_rows() const;

    [[nodiscard]] uint32_t get_cols() const;

    friend std::istream &operator>>(std::istream &input, GraphGuidance &gg);

    friend std::ostream &operator<<(std::ostream &output, const GraphGuidance &gg);
};

GraphGuidance &get_gg();

} // namespace straple
