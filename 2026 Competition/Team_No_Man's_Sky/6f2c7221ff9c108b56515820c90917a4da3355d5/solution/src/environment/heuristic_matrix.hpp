#pragma once

#include <environment/graph.hpp>


namespace straple {

class HeuristicMatrix {
    // matrix[target (map pos)][source (graph node)] = dist[source -> target]
    std::vector<std::vector<uint16_t>> matrix;

    void build(uint32_t source, const Graph &graph);

public:
    HeuristicMatrix() = default;

    explicit HeuristicMatrix(const Graph &graph);

    // source is graph node
    // target is map pos
    // if dest is NONE(zero), then returns INVALID_DIST
    [[nodiscard]] uint32_t get(uint32_t source, uint32_t target) const;
};

HeuristicMatrix &get_hm();

} // namespace straple
