#pragma once

#include <Objects/Basic/time.hpp>
#include <Objects/Environment/graph.hpp>
#include <Objects/Environment/map.hpp>

#include <SharedEnv.h>

class DynamicHeuristicMatrix {
public:
    DynamicHeuristicMatrix() = default;
    DynamicHeuristicMatrix(const Map &map, const Graph &graph);

    void update(SharedEnvironment &env, TimePoint end_time);

    // source graph node -> target map position
    [[nodiscard]] uint32_t get(uint32_t source, uint32_t target) const;
};

DynamicHeuristicMatrix &get_dhm();
