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
//
// Edge model:
//   * Undirected (`to_edge`): unique id per unordered cell-pair (a,b).
//     Используется большинством EPIBT*-планировщиков для cell-pair брони
//     и swap-conflict. id=0 — нет ребра / WAIT/ROTATE / стенка.
//   * Directed (`to_directed_edge`): unique id per ordered cell-pair (a→b).
//     Используется EPIBTX для разделения «въезд в клетку» vs «выезд из
//     клетки» при FW (см. solution/src/planner/epibtx/). id=0 — нет ребра.
//     `to_directed_edge[(A→E)][FORWARD]` ≠ `to_directed_edge[(B→W)][FORWARD]`,
//     то есть встречные направления имеют разные id.
class Graph {

    // pos_to_node[pos][dir] = graph node
    std::vector<std::array<uint32_t, DIRECTIONS_NUM>> pos_to_node;

    std::vector<Position> node_to_pos;

    std::vector<std::array<uint32_t, ACTIONS_NUM>> to_node;

    std::vector<std::array<uint32_t, ACTIONS_NUM>> to_edge;

    std::vector<std::array<uint32_t, ACTIONS_NUM>> to_directed_edge;

    std::vector<std::array<uint32_t, ACTIONS_NUM>> weight;

    // forward_edges[node] = 6 directed-edge id, нужных EPIBTX*-планировщикам
    // для FORWARD-резерваций. Полностью определяется (pos_a, dir_a) = node:
    //   pos_b      = position соседа в направлении dir_a (target FW),
    //   dir_back   = (dir_a + 2) % 4,
    //   dir_perp1  = (dir_a + 1) % 4,
    //   dir_perp2  = (dir_a + 3) % 4,
    //   pos_a_p1/p2 = соседи pos_a в перпендикулярных направлениях.
    //   [0] FW-edge (pos_a, dir_a)        — выезд из A
    //   [1] FW-edge (pos_b, dir_back)     — встречный (swap)
    //   [2] FW-edge (pos_a_p1, dir_perp2) — ортогональный въезд в A1→A
    //   [3] FW-edge (pos_a_p2, dir_perp1) — ортогональный въезд в A2→A
    //   [4] FW-edge (pos_b, dir_perp1)    — ортогональный выезд из B
    //   [5] FW-edge (pos_b, dir_perp2)    — ортогональный выезд из B
    // Если у node нет валидного forward (стенка/край) — массив нулей.
    // Память: nodes_size × 24 байт (~366 MB на 2000×2000).
    std::vector<std::array<uint32_t, 6>> forward_edges;

    // Предпосчитанная per-(node, action) таблица резервации. Для node=pos+dir и
    // действия (FORWARD/ROTATE/COUNTER_ROTATE/WAIT) хранит ГОТОВЫЕ списки клеток и
    // направленных рёбер, которые это действие резервирует — строится ОДИН раз в
    // ctor (build_action_reservations), hot-path только читает (get_action_reservation).
    // Модель (default): 1 клетка-назначения (pos после действия) + при FORWARD
    // masked forward_edges. CSR-раскладка по индексу i = node*ACTIONS_NUM + action:
    //   клетки   = cell_data[cell_off[i] .. cell_off[i+1])
    //   рёбра    = edge_data[edge_off[i] .. edge_off[i+1])
    //   next node (для обхода операции) = action_resv_next[i].
    // Память O(nodes): на iron (13.6M nodes) ~1 ГБ (vs ~26 ГБ для per-операции).
    std::vector<uint32_t> action_resv_next;
    std::vector<uint32_t> action_resv_cell_off;
    std::vector<uint32_t> action_resv_cell_data;
    std::vector<uint32_t> action_resv_edge_off;
    std::vector<uint32_t> action_resv_edge_data;

    void build_action_reservations();

    uint32_t edges_size = 0;

    uint32_t directed_edges_size = 0;

public:
    // View в предпосчитанные списки клеток/рёбер действия (указатели в flat-массивы
    // Graph, живут пока жив Graph). next_node — узел после действия (для обхода).
    struct ActionReservation {
        uint32_t next_node = 0;
        const uint32_t *cells = nullptr;
        uint32_t cell_count = 0;
        const uint32_t *edges = nullptr;
        uint32_t edge_count = 0;
    };

    Graph() = default;

    explicit Graph(const Map &map, const GraphGuidance &gg);

    [[nodiscard]] uint32_t get_nodes_size() const;

    [[nodiscard]] uint32_t get_edges_size() const;

    [[nodiscard]] uint32_t get_directed_edges_size() const;

    [[nodiscard]] Position get_pos(uint32_t node) const;

    [[nodiscard]] uint32_t get_node(const Position &pos) const;

    [[nodiscard]] uint32_t get_node(uint32_t pos, uint32_t dir) const;

    [[nodiscard]] uint32_t get_to_node(uint32_t node, uint32_t action) const;

    [[nodiscard]] uint32_t get_to_edge(uint32_t node, uint32_t action) const;

    [[nodiscard]] uint32_t get_to_directed_edge(uint32_t node, uint32_t action) const;

    [[nodiscard]] const std::array<uint32_t, 6> &get_forward_edges(uint32_t node) const;

    // Предпосчитанные клетки+рёбра, резервируемые действием `action` из `node`.
    [[nodiscard]] ActionReservation get_action_reservation(uint32_t node, uint32_t action) const;

    [[nodiscard]] uint32_t get_weight(uint32_t node, uint32_t action) const;
};

Graph &get_graph();

} // namespace straple
