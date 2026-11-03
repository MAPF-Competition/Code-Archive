#pragma once

#include <environment/environment.hpp>
#include <planner/tfog_pibt/types.hpp>


namespace straple {

namespace tfog_pibt {

void build_adjacency(const Environment *env, AdjacencyList &out);

[[nodiscard]] int direction_of(int location, int neighbor_location, int cols);

}// namespace tfog_pibt

}// namespace straple
