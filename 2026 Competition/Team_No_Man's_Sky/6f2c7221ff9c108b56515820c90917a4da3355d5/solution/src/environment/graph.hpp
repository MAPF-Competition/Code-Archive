#pragma once

#include <environment/graph_guidance.hpp>
#include <environment/map.hpp>
#include <environment/position.hpp>

#include <array>
#include <cstdint>
#include <vector>

namespace straple {

// Contains information about graph.
// About edges, transform position to node and back.
// Undirected edges.
// 0 = NONE
class Graph {

    // pos_to_node[pos][dir] = graph node
    std::vector<std::array<uint32_t, DIRECTIONS_NUM>> pos_to_node;

    std::vector<Position> node_to_pos;

    std::vector<std::array<uint32_t, ACTIONS_NUM>> to_node;

    std::vector<std::array<uint32_t, ACTIONS_NUM>> to_edge;

    std::vector<std::array<uint32_t, ACTIONS_NUM>> weight;

    uint32_t edges_size = 0;

public:
    Graph() = default;

    explicit Graph(const Map &map, const GraphGuidance &gg);

    [[nodiscard]] uint32_t get_nodes_size() const;

    [[nodiscard]] uint32_t get_edges_size() const;

    [[nodiscard]] Position get_pos(uint32_t node) const;

    [[nodiscard]] uint32_t get_node(const Position &pos) const;

    [[nodiscard]] uint32_t get_node(uint32_t pos, uint32_t dir) const;

    [[nodiscard]] uint32_t get_to_node(uint32_t node, uint32_t action) const;

    [[nodiscard]] uint32_t get_to_edge(uint32_t node, uint32_t action) const;

    [[nodiscard]] uint32_t get_weight(uint32_t node, uint32_t action) const;
};

Graph &get_graph();

} // namespace straple
