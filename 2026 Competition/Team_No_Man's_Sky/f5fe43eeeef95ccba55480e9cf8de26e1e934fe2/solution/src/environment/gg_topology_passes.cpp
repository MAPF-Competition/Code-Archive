#include <environment/gg_topology_passes.hpp>

#include <environment/graph_guidance.hpp>
#include <environment/map.hpp>
#include <environment/map_topology.hpp>
#include <environment/position.hpp>
#include <utils/debug_log.hpp>
#include <utils/env.hpp>

#include <vector>


namespace straple {

namespace {

constexpr uint32_t kForwardAction = 0u;

// FW-вес с прибавкой, зажатый ниже BLOCKED_WEIGHT (sentinel не создаём случайно;
// уже заблокированное не разблокируем).
uint32_t bumped_weight(uint32_t weight, uint32_t bump) {
    if (bump == 0u || weight == BLOCKED_WEIGHT) {
        return weight;
    }
    if (weight >= BLOCKED_WEIGHT - bump) {
        return BLOCKED_WEIGHT - 1u;
    }
    return weight + bump;
}

// Битмаска свободных ортогональных соседей клетки (бит dir установлен, если
// FORWARD из клетки в направлении dir ведёт в свободную клетку карты).
uint8_t free_neighbor_mask(uint32_t cell) {
    uint8_t mask = 0u;
    for (uint32_t dir = 0u; dir < DIRECTIONS_NUM; dir++) {
        const Position moved = Position(cell, dir).move_forward();
        if (moved.is_valid()) {
            mask |= static_cast<uint8_t>(1u << dir);
        }
    }
    return mask;
}

// Строгий коридор: ровно два свободных соседа, противоположные. Возвращает
// true и пишет пару осевых направлений в axis_dir_a/axis_dir_b.
bool corridor_axis(uint8_t neighbor_mask, uint32_t &axis_dir_a, uint32_t &axis_dir_b) {
    if (neighbor_mask == 0b0101u) {  // EAST + WEST
        axis_dir_a = 0u;
        axis_dir_b = 2u;
        return true;
    }
    if (neighbor_mask == 0b1010u) {  // SOUTH + NORTH
        axis_dir_a = 1u;
        axis_dir_b = 3u;
        return true;
    }
    return false;
}

uint8_t popcount4(uint8_t mask) {
    return static_cast<uint8_t>(((mask >> 0u) & 1u) + ((mask >> 1u) & 1u)
                                + ((mask >> 2u) & 1u) + ((mask >> 3u) & 1u));
}

} // namespace

void apply_gg_topology_passes(GraphGuidance &gg, const Map &map) {
    const uint32_t contraflow_bump = env_u32("LORR_GG_CONTRAFLOW_BUMP", 0u);
    const uint32_t vertex_delay = env_u32("LORR_GG_VERTEX_DELAY", 0u);
    const uint32_t bridge_bump = env_u32("LORR_GG_BRIDGE_BUMP", 0u);
    const bool one_way = env_u32("LORR_GG_ONEWAY_ENABLE", 0u) != 0u;
    if (contraflow_bump == 0u && vertex_delay == 0u && bridge_bump == 0u && !one_way) {
        return;
    }

    const uint32_t map_size = map.get_size();
    std::vector<uint8_t> neighbor_mask(map_size, 0u);
    for (uint32_t cell = 1u; cell < map_size; cell++) {
        if (map.is_free(cell)) {
            neighbor_mask[cell] = free_neighbor_mask(cell);
        }
    }

    // One-way кандидатов собираем ДО мутирующих пассов — по ЧИСТЫМ весам
    // источника (иначе vertex-delay/contraflow-бампы сместили бы выбор
    // «анти-потокового» направления). Применение блоков — в конце.
    std::vector<uint8_t> one_way_pre_blocked;
    std::vector<topology::DirectedEdge> one_way_candidates;
    if (one_way) {
        one_way_pre_blocked.assign(map_size, 0u);
        for (uint32_t cell = 1u; cell < map_size; cell++) {
            if (!map.is_free(cell)) {
                continue;
            }
            for (uint32_t dir = 0u; dir < DIRECTIONS_NUM; dir++) {
                if (((neighbor_mask[cell] >> dir) & 1u) != 0u
                    && gg.get(Position(cell, dir), kForwardAction) == BLOCKED_WEIGHT) {
                    one_way_pre_blocked[cell] |= static_cast<uint8_t>(1u << dir);
                }
            }
            uint32_t axis_dir_a = 0u;
            uint32_t axis_dir_b = 0u;
            if (!corridor_axis(neighbor_mask[cell], axis_dir_a, axis_dir_b)) {
                continue;
            }
            const uint32_t weight_a = gg.get(Position(cell, axis_dir_a), kForwardAction);
            const uint32_t weight_b = gg.get(Position(cell, axis_dir_b), kForwardAction);
            if (weight_a == BLOCKED_WEIGHT || weight_b == BLOCKED_WEIGHT) {
                continue;
            }
            if (weight_a > weight_b) {
                one_way_candidates.emplace_back(cell, axis_dir_a);
            } else if (weight_b > weight_a) {
                one_way_candidates.emplace_back(cell, axis_dir_b);
            }
        }
    }

    // Contraflow (TFOG f_uv·f_vu-прокси): в строгом коридоре усилить уже
    // существующую snake-асимметрию — анти-потоковое направление дорожает.
    if (contraflow_bump > 0u) {
        uint32_t touched = 0u;
        for (uint32_t cell = 1u; cell < map_size; cell++) {
            uint32_t axis_dir_a = 0u;
            uint32_t axis_dir_b = 0u;
            if (!map.is_free(cell)
                || !corridor_axis(neighbor_mask[cell], axis_dir_a, axis_dir_b)) {
                continue;
            }
            const Position facing_a(cell, axis_dir_a);
            const Position facing_b(cell, axis_dir_b);
            const uint32_t weight_a = gg.get(facing_a, kForwardAction);
            const uint32_t weight_b = gg.get(facing_b, kForwardAction);
            if (weight_a == BLOCKED_WEIGHT || weight_b == BLOCKED_WEIGHT) {
                continue;
            }
            if (weight_a > weight_b) {
                gg.set(facing_a, kForwardAction, bumped_weight(weight_a, contraflow_bump));
                touched++;
            } else if (weight_b > weight_a) {
                gg.set(facing_b, kForwardAction, bumped_weight(weight_b, contraflow_bump));
                touched++;
            }
        }
        DEBUG_LOG("[gg_topology] contraflow bump=", contraflow_bump,
                  ": corridor cells touched=", touched);
    }

    // Vertex-delay (CMPP/TFOG p_v): FW-вход в junction дорожает ∝ (deg−2).
    if (vertex_delay > 0u) {
        uint32_t touched = 0u;
        for (uint32_t cell = 1u; cell < map_size; cell++) {
            if (!map.is_free(cell)) {
                continue;
            }
            const uint8_t degree = popcount4(neighbor_mask[cell]);
            if (degree < 3u) {
                continue;
            }
            const uint32_t delay = vertex_delay * (degree - 2u);
            for (uint32_t dir = 0u; dir < DIRECTIONS_NUM; dir++) {
                if (((neighbor_mask[cell] >> dir) & 1u) == 0u) {
                    continue;
                }
                const uint32_t neighbor_cell =
                        Position(cell, dir).move_forward().get_pos();
                const uint32_t dir_into = (dir + 2u) % DIRECTIONS_NUM;
                const Position entering(neighbor_cell, dir_into);
                const uint32_t weight = gg.get(entering, kForwardAction);
                if (weight == BLOCKED_WEIGHT) {
                    continue;
                }
                gg.set(entering, kForwardAction, bumped_weight(weight, delay));
                touched++;
            }
        }
        DEBUG_LOG("[gg_topology] vertex delay=", vertex_delay,
                  ": junction entries touched=", touched);
    }

    // Bridge-штраф (GG-03): FW по мостам дороже в обе стороны, без блокировки.
    if (bridge_bump > 0u) {
        const std::vector<uint8_t> bridges = topology::bridge_edges(map);
        uint32_t touched = 0u;
        auto bump_directed = [&](uint32_t from_cell, uint32_t dir) {
            const Position from(from_cell, dir);
            const uint32_t weight = gg.get(from, kForwardAction);
            if (weight == BLOCKED_WEIGHT) {
                return;
            }
            gg.set(from, kForwardAction, bumped_weight(weight, bridge_bump));
            touched++;
        };
        for (uint32_t cell = 1u; cell < map_size; cell++) {
            if ((bridges[cell] & 1u) != 0u) {  // мост cell ↔ EAST-сосед
                bump_directed(cell, 0u);
                bump_directed(cell + 1u, 2u);
            }
            if ((bridges[cell] & 2u) != 0u) {  // мост cell ↔ SOUTH-сосед
                bump_directed(cell, 1u);
                bump_directed(cell + map.get_cols(), 3u);
            }
        }
        DEBUG_LOG("[gg_topology] bridge bump=", bridge_bump,
                  ": bridge FW entries touched=", touched);
    }

    // One-way (GG-09, MGGO + ERS): блокируем анти-потоковое направление строгих
    // коридоров (кандидаты собраны ВЫШЕ по чистым весам), ERS оставляет только
    // блоки, сохраняющие сильную связность каждой компоненты.
    if (one_way) {
        const std::vector<topology::DirectedEdge> accepted = topology::ers_filter_one_way(
                map, one_way_candidates, one_way_pre_blocked);
        for (const topology::DirectedEdge &edge : accepted) {
            gg.set(Position(edge.first, edge.second), kForwardAction, BLOCKED_WEIGHT);
        }
        DEBUG_LOG("[gg_topology] one-way: candidates=", one_way_candidates.size(),
                  " accepted after ERS=", accepted.size());
    }
}

} // namespace straple
