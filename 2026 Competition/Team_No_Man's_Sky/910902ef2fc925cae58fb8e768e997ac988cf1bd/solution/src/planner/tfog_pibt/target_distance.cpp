#include <planner/tfog_pibt/target_distance.hpp>

#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/map.hpp>
#include <planner/tfog_pibt/types.hpp>

#include <vector>


namespace straple {

namespace tfog_pibt {

namespace {

// Кеш `pos_1based → graph_node` для ориентации EAST (0). Карта и граф статичны
// в течение прогона, поэтому одна индексация в массив заменяет
// `Position(...) + Graph::get_node(...)` в hot-path PIBT/A*. 0 — sentinel
// (тот же, что у Graph::get_node для невалидной клетки).
std::vector<uint32_t> &graph_node_cache() {
    static std::vector<uint32_t> cache;
    return cache;
}

}// namespace

void prime_graph_node_cache() {
    const uint32_t map_size = get_map().get_size();
    std::vector<uint32_t> &cache = graph_node_cache();
    cache.assign(map_size, 0u);
    // Map использует 1-based pos: pos=0 — sentinel, реальные клетки в [1, size).
    for (uint32_t pos = 1; pos < map_size; pos++) {
        if (!get_map().is_free(pos)) {
            continue;
        }
        const Position p(pos, 0u);
        if (!p.is_valid()) {
            continue;
        }
        cache[pos] = get_graph().get_node(p);
    }
}

int hm_distance(int source_loc, int target_loc) {
    if (source_loc < 0 || target_loc < 0) {
        return kInfDistance;
    }
    const uint32_t source_pos_1based = static_cast<uint32_t>(source_loc) + 1u;
    const uint32_t target_pos_1based = static_cast<uint32_t>(target_loc) + 1u;
    const std::vector<uint32_t> &cache = graph_node_cache();
    if (source_pos_1based >= cache.size()) {
        return kInfDistance;
    }
    const uint32_t source_node = cache[source_pos_1based];
    if (source_node == 0) {
        return kInfDistance;
    }
    const uint32_t raw = get_hm().get(source_node, target_pos_1based);
    if (raw == HeuristicMatrix::kInvalidDist) {
        return kInfDistance;
    }
    return static_cast<int>(raw);
}

}// namespace tfog_pibt

}// namespace straple
