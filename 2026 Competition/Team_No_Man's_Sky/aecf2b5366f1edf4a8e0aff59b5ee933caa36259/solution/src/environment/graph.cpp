#include <environment/graph.hpp>

#include <environment/info.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>

#include <map>


namespace straple {

Graph::Graph(const Map &map, const GraphGuidance &gg) {
    pos_to_node.resize(map.get_size());
    node_to_pos.resize(1);
    for (uint32_t pos = 1; pos < map.get_size(); pos++) {
        if (!map.is_free(pos)) {
            continue;
        }
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            Position p(pos, dir);
            ASSERT(p.is_valid(), 181, "p is invalid");
            pos_to_node[pos][dir] = node_to_pos.size();
            node_to_pos.push_back(p);
        }
    }

    to_node.resize(node_to_pos.size());
    to_edge.resize(node_to_pos.size());
    to_directed_edge.resize(node_to_pos.size());
    weight.resize(node_to_pos.size());

    std::map<std::pair<uint32_t, uint32_t>, uint32_t> edges;
    std::map<std::pair<uint32_t, uint32_t>, uint32_t> directed_edges;
    for (uint32_t node = 1; node < node_to_pos.size(); node++) {
        for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
            const Position p = node_to_pos[node];
            const Position to = p.simulate(static_cast<ActionType>(action));
            if (!to.is_valid()) {
                continue;
            }

            const uint32_t w = gg.get(p, action);
            // BLOCKED_WEIGHT (sentinel из GG-дампа, "x" в .txt) означает
            // «действие в этой клетке полностью запрещено». Оставляем
            // to_node/weight нулями (как для невалидной соседней клетки) —
            // планировщик увидит to_node==0 и не выберет это действие.
            if (w == BLOCKED_WEIGHT) {
                continue;
            }

            to_node[node][action] = get_node(to);
            weight[node][action] = w;

            const uint32_t a_pos = p.get_pos();
            const uint32_t b_pos = to.get_pos();

            if (a_pos == b_pos) {
                continue;
            }

            // --- Undirected edge: id per unordered pair (min, max). ---
            {
                uint32_t a = a_pos;
                uint32_t b = b_pos;
                if (a > b) {
                    std::swap(a, b);
                }
                if (!edges.count({a, b})) {
                    edges[{a, b}] = edges.size() + 1;
                }
                to_edge[node][action] = edges[{a, b}];
            }

            // --- Directed edge: id per ordered pair (from, to). ---
            // (A→B) и (B→A) получают РАЗНЫЕ id. Используется в EPIBTX для
            // блокировки swap (через хранение обоих id) и ортогональных
            // въездов/выездов при FW.
            {
                const auto key = std::make_pair(a_pos, b_pos);
                auto it = directed_edges.find(key);
                if (it == directed_edges.end()) {
                    const uint32_t new_id = directed_edges.size() + 1;
                    directed_edges[key] = new_id;
                    to_directed_edge[node][action] = new_id;
                } else {
                    to_directed_edge[node][action] = it->second;
                }
            }
        }
    }
    edges_size = edges.size() + 1;
    directed_edges_size = directed_edges.size() + 1;

    // Precompute forward_edges для всех nodes. Логика идентична функциям
    // directed_edge_for_forward / neighbor_pos_in_dir / compute_forward_directed_edges
    // в epibtx*/msepibtx (include_ortho=true), вынесенным сюда, чтобы заменить
    // ~12 cache-miss-prone обращений на один lookup.
    // f_edge_mask (config) задаёт, какие из 6 рёбер реально резервируются:
    // немаскированные зануляются здесь, и hot-path их пропускает (edge_id==0).
    // Так «что резервировать» решается ОДИН раз на построении, чтение остаётся
    // быстрым и симметричным во всех reader'ах.
    forward_edges.assign(node_to_pos.size(), std::array<uint32_t, 6>{0, 0, 0, 0, 0, 0});
    const uint32_t f_edge_mask_cfg = get_config().planner.epibtx.f_edge_mask;
    const uint32_t f_edge_mask_dense = get_config().planner.epibtx.f_edge_mask_dense;
    // Map-gated базовая маска (санкционированный map-split): малые/плотные типы
    // {SIMPLE,ROOM,MAZE,RANDOM} используют f_edge_mask_dense (напр. 15 = drop B-exit,
    // dense-LNS +1.86%), warehouse/game/city/iron — f_edge_mask (51, fulfill-safe;
    // mask 15 танкает открытый warehouse −21%). f_edge_mask_dense == f_edge_mask → байт-в-байт.
    const MapType map_type_for_edges = get_map_type();
    const bool dense_map = map_type_for_edges == MapType::SIMPLE
            || map_type_for_edges == MapType::ROOM
            || map_type_for_edges == MapType::MAZE
            || map_type_for_edges == MapType::RANDOM;
    const uint32_t f_edge_mask = (f_edge_mask_dense != f_edge_mask_cfg && dense_map)
            ? f_edge_mask_dense
            : f_edge_mask_cfg;
    const uint32_t f_edge_mask_junction = get_config().planner.epibtx.f_edge_mask_junction;
    // Топологический вариант (task 28): junction-клеткам (>= 3 свободных ортогональных
    // соседей) — отдельная маска. При junction == open (default) ветка ниже даёт тот же
    // mask для всех узлов → байт-в-байт. Сравнение с config-дефолтом (не map-gated
    // f_edge_mask), иначе map-split спуриозно активировал бы junction-override.
    const bool topological_mask = f_edge_mask_junction != f_edge_mask_cfg;

    const uint32_t forward_action = static_cast<uint32_t>(ActionType::FORWARD);

    auto edge_for_forward = [&](uint32_t pos, uint32_t dir) -> uint32_t {
        if (!pos) {
            return 0;
        }
        const uint32_t n = pos_to_node[pos][dir];
        if (!n) {
            return 0;
        }
        return to_directed_edge[n][forward_action];
    };

    auto neighbor_pos_forward = [&](uint32_t pos, uint32_t dir) -> uint32_t {
        if (!pos) {
            return 0;
        }
        const uint32_t n = pos_to_node[pos][dir];
        if (!n) {
            return 0;
        }
        const uint32_t tn = to_node[n][forward_action];
        if (!tn) {
            return 0;
        }
        return node_to_pos[tn].get_pos();
    };

    for (uint32_t node = 1; node < node_to_pos.size(); node++) {
        const uint32_t to_n = to_node[node][forward_action];
        if (!to_n) {
            continue;
        }
        const Position p_from = node_to_pos[node];
        const uint32_t pos_a = p_from.get_pos();
        const uint32_t pos_b = node_to_pos[to_n].get_pos();
        const uint32_t dir_forward = p_from.get_dir();
        const uint32_t dir_back = (dir_forward + 2u) % DIRECTIONS_NUM;
        const uint32_t dir_perp1 = (dir_forward + 1u) % DIRECTIONS_NUM;
        const uint32_t dir_perp2 = (dir_forward + 3u) % DIRECTIONS_NUM;

        auto &edges_arr = forward_edges[node];
        edges_arr[0] = edge_for_forward(pos_a, dir_forward);
        edges_arr[1] = edge_for_forward(pos_b, dir_back);

        const uint32_t pos_a_perp1 = neighbor_pos_forward(pos_a, dir_perp1);
        if (pos_a_perp1) {
            edges_arr[2] = edge_for_forward(pos_a_perp1, dir_perp2);
        }
        const uint32_t pos_a_perp2 = neighbor_pos_forward(pos_a, dir_perp2);
        if (pos_a_perp2) {
            edges_arr[3] = edge_for_forward(pos_a_perp2, dir_perp1);
        }

        edges_arr[4] = edge_for_forward(pos_b, dir_perp1);
        edges_arr[5] = edge_for_forward(pos_b, dir_perp2);

        uint32_t applied_mask = f_edge_mask;
        if (topological_mask) {
            uint32_t free_neighbors = 0;
            for (uint32_t neighbor_dir = 0; neighbor_dir < DIRECTIONS_NUM; neighbor_dir++) {
                if (neighbor_pos_forward(pos_a, neighbor_dir) != 0) {
                    free_neighbors++;
                }
            }
            if (free_neighbors >= 3) {
                applied_mask = f_edge_mask_junction;
            }
        }
        for (uint32_t i = 0; i < 6; i++) {
            if ((applied_mask & (1u << i)) == 0u) {
                edges_arr[i] = 0;
            }
        }
    }

    build_action_reservations();
}

// Предпосчёт per-(node, action) списков резервируемых клеток и рёбер. ОДНО место,
// где решается «что резервирует действие». Модель (default, байт-в-байт с прежней
// per-depth логикой EPIBTX): любое действие резервирует клетку-назначения
// poses-after-action (= get_pos(to_node)); FORWARD дополнительно — masked
// forward_edges (немаскированные уже занулены f_edge_mask). node 0 (sentinel) и
// невалидные действия (to_node==0, напр. FORWARD в стену) дают клетку 0 и пустые
// рёбра — такие (node,action) встречаются только у off-grid операций, которые
// планер отбраковывает (validate_path), поэтому на достижимых операциях совпадает
// с poses_path/forward_edges бит-в-бит.
void Graph::build_action_reservations() {
    const std::size_t nodes = node_to_pos.size();
    const std::size_t slots = nodes * ACTIONS_NUM;
    const uint32_t forward_action = static_cast<uint32_t>(ActionType::FORWARD);

    action_resv_next.assign(slots, 0);
    action_resv_cell_off.assign(slots + 1, 0);
    action_resv_edge_off.assign(slots + 1, 0);
    action_resv_cell_data.clear();
    action_resv_edge_data.clear();
    action_resv_cell_data.reserve(slots);
    action_resv_edge_data.reserve(nodes);

    for (std::size_t node = 0; node < nodes; node++) {
        for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
            const std::size_t i = node * ACTIONS_NUM + action;
            action_resv_cell_off[i] = static_cast<uint32_t>(action_resv_cell_data.size());
            action_resv_edge_off[i] = static_cast<uint32_t>(action_resv_edge_data.size());
            if (node == 0) {
                continue;
            }
            const uint32_t to_n = to_node[node][action];
            action_resv_next[i] = to_n;
            const uint32_t cell = to_n ? node_to_pos[to_n].get_pos() : 0u;
            action_resv_cell_data.push_back(cell);
            if (action == forward_action) {
                for (const uint32_t edge_id : forward_edges[node]) {
                    if (edge_id != 0) {
                        action_resv_edge_data.push_back(edge_id);
                    }
                }
            }
        }
    }
    action_resv_cell_off[slots] = static_cast<uint32_t>(action_resv_cell_data.size());
    action_resv_edge_off[slots] = static_cast<uint32_t>(action_resv_edge_data.size());
}

Graph::ActionReservation Graph::get_action_reservation(uint32_t node, uint32_t action) const {
    ASSERT(node < node_to_pos.size(), 203, "invalid node");
    ASSERT(action < ACTIONS_NUM, 204, "invalid action");
    const std::size_t i = static_cast<std::size_t>(node) * ACTIONS_NUM + action;
    ActionReservation res;
    res.next_node = action_resv_next[i];
    const uint32_t cell_begin = action_resv_cell_off[i];
    res.cells = action_resv_cell_data.data() + cell_begin;
    res.cell_count = action_resv_cell_off[i + 1] - cell_begin;
    const uint32_t edge_begin = action_resv_edge_off[i];
    res.edges = action_resv_edge_data.data() + edge_begin;
    res.edge_count = action_resv_edge_off[i + 1] - edge_begin;
    return res;
}

uint32_t Graph::get_nodes_size() const {
    return node_to_pos.size();
}

uint32_t Graph::get_edges_size() const {
    return edges_size;
}

uint32_t Graph::get_directed_edges_size() const {
    return directed_edges_size;
}

Position Graph::get_pos(uint32_t node) const {
    ASSERT(0 < node && node < node_to_pos.size(), 182, "invalid node: " + std::to_string(node));
    return node_to_pos[node];
}

uint32_t Graph::get_node(const Position &pos) const {
    ASSERT(pos.get_pos() < pos_to_node.size(), 183, "invalid pos");
    ASSERT(pos.is_valid(), 184, "invalid pos");

    ASSERT(pos.get_dir() < DIRECTIONS_NUM, 185, "invalid dir");
    return pos_to_node[pos.get_pos()][pos.get_dir()];
}

uint32_t Graph::get_node(uint32_t pos, uint32_t dir) const {
    ASSERT(pos < pos_to_node.size(), 186, "invalid pos");
    ASSERT(dir < DIRECTIONS_NUM, 187, "invalid dir");
    return pos_to_node[pos][dir];
}

uint32_t Graph::get_to_node(uint32_t node, uint32_t action) const {
    ASSERT(0 < node && node < to_node.size(), 188, "invalid node");
    ASSERT(action < ACTIONS_NUM, 189, "invalid action");
    return to_node[node][action];
}

uint32_t Graph::get_to_edge(uint32_t node, uint32_t action) const {
    ASSERT(0 < node && node < to_edge.size(), 190, "invalid node");
    ASSERT(action < ACTIONS_NUM, 191, "invalid action");
    return to_edge[node][action];
}

uint32_t Graph::get_to_directed_edge(uint32_t node, uint32_t action) const {
    ASSERT(0 < node && node < to_directed_edge.size(), 200, "invalid node");
    ASSERT(action < ACTIONS_NUM, 201, "invalid action");
    return to_directed_edge[node][action];
}

const std::array<uint32_t, 6> &Graph::get_forward_edges(uint32_t node) const {
    ASSERT(node < forward_edges.size(), 202, "invalid node");
    return forward_edges[node];
}

uint32_t Graph::get_weight(uint32_t node, uint32_t action) const {
    ASSERT(0 < node && node < to_edge.size(), 192, "invalid node");
    ASSERT(action < ACTIONS_NUM, 193, "invalid action");
    return weight[node][action];
}

Graph &get_graph() {
    static Graph graph;
    return graph;
}

} // namespace straple
