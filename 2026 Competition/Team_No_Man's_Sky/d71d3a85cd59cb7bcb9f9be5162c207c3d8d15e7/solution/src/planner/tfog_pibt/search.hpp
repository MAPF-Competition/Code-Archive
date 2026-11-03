#pragma once

#include <environment/environment.hpp>
#include <planner/tfog_pibt/node_pool.hpp>
#include <planner/tfog_pibt/types.hpp>


namespace straple {

namespace tfog_pibt {

// Flow-aware A* поиск guide-path. h(loc) = HM(loc, goal); приоритет узла —
// f + контра-поток + load на пути. Возвращает true, если goal достигнут.
bool find_traffic_aware_path(const Environment *env, const AdjacencyList &adjacency,
                             const std::vector<EdgeFlow> &flow, NodePool &pool,
                             int start, int goal, Path &out_path);

}// namespace tfog_pibt

}// namespace straple
