#include <environment/component_field.hpp>

#include <utils/assert.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <mutex>
#include <queue>
#include <utility>
#include <vector>

namespace straple {

std::istream &operator>>(std::istream &input, ComponentField &field) {
    input >> field.rows >> field.cols;
    ASSERT(field.rows > 0 && field.cols > 0, 941, "component field: empty dimensions");
    const size_t total = static_cast<size_t>(field.rows) * field.cols;
    std::vector<int32_t> raw(total, -1);
    for (size_t i = 0; i < total; i++) {
        input >> raw[i];
    }
    // Нарисованные id могут быть разреженными (0, 1, 5, 17) — переиндексируем в
    // плотные [0, components) с сохранением порядка возрастания.
    std::map<int32_t, int32_t> dense_of_raw;
    for (const int32_t raw_id : raw) {
        if (raw_id >= 0) {
            dense_of_raw.emplace(raw_id, 0);
        }
    }
    int32_t next_dense = 0;
    for (auto &entry : dense_of_raw) {
        entry.second = next_dense++;
    }
    field.components = static_cast<uint32_t>(dense_of_raw.size());
    ASSERT(field.components <= 1024, 942,
           "component field: too many components (>1024) — K^2 tables would explode");
    field.cell_component.assign(total + 1, -1);
    for (size_t i = 0; i < total; i++) {
        if (raw[i] >= 0) {
            field.cell_component[i + 1] = dense_of_raw.at(raw[i]);
        }
    }
    field.build_graph();
    return input;
}

void ComponentField::build_graph() {
    component_cells.assign(components, 0);
    edge_capacity.clear();
    edge_portal.clear();
    edge_comp_a.clear();
    edge_comp_b.clear();
    weighted_built = false;
    edges = 0;
    if (components == 0) {
        edge_index.clear();
        path_next.clear();
        component_rep.clear();
        return;
    }
    edge_index.assign(static_cast<size_t>(components) * components, -1);

    std::vector<std::vector<uint32_t>> edge_contact_cells;
    const auto touch_edge = [this, &edge_contact_cells](
            const int32_t a, const int32_t b, const size_t contact_pos) {
        if (b < 0 || b == a) {
            return;
        }
        int32_t edge_id = edge_index[static_cast<size_t>(a) * components + b];
        if (edge_id < 0) {
            edge_id = static_cast<int32_t>(edges++);
            edge_index[static_cast<size_t>(a) * components + b] = edge_id;
            edge_index[static_cast<size_t>(b) * components + a] = edge_id;
            edge_capacity.push_back(0);
            edge_comp_a.push_back(a);
            edge_comp_b.push_back(b);
            edge_contact_cells.emplace_back();
        }
        edge_capacity[edge_id]++;
        edge_contact_cells[edge_id].push_back(static_cast<uint32_t>(contact_pos));
    };

    std::vector<uint64_t> sum_x(components, 0);
    std::vector<uint64_t> sum_y(components, 0);
    for (uint32_t x = 0; x < rows; x++) {
        for (uint32_t y = 0; y < cols; y++) {
            const size_t pos = static_cast<size_t>(x) * cols + y + 1;
            const int32_t c = cell_component[pos];
            if (c < 0) {
                continue;
            }
            component_cells[c]++;
            sum_x[c] += x;
            sum_y[c] += y;
            if (y + 1 < cols) {
                touch_edge(c, cell_component[pos + 1], pos);
            }
            if (x + 1 < rows) {
                touch_edge(c, cell_component[pos + cols], pos);
            }
        }
    }

    // Портал ребра — средняя контактная клетка (для weighted-дистанций дверей).
    edge_portal.resize(edges);
    for (uint32_t e = 0; e < edges; e++) {
        const auto &contacts = edge_contact_cells[e];
        edge_portal[e] = contacts[contacts.size() / 2];
    }

    // Представитель компоненты — её клетка, ближайшая к центроиду (для
    // weighted-путей «изнутри компоненты»).
    component_rep.assign(components, 0);
    std::vector<uint32_t> best_dist(components, std::numeric_limits<uint32_t>::max());
    for (uint32_t x = 0; x < rows; x++) {
        for (uint32_t y = 0; y < cols; y++) {
            const size_t pos = static_cast<size_t>(x) * cols + y + 1;
            const int32_t c = cell_component[pos];
            if (c < 0) {
                continue;
            }
            const uint32_t cx = static_cast<uint32_t>(sum_x[c] / component_cells[c]);
            const uint32_t cy = static_cast<uint32_t>(sum_y[c] / component_cells[c]);
            const uint32_t d = (x > cx ? x - cx : cx - x) + (y > cy ? y - cy : cy - y);
            if (d < best_dist[c]) {
                best_dist[c] = d;
                component_rep[c] = static_cast<uint32_t>(pos);
            }
        }
    }

    std::vector<std::vector<uint32_t>> adjacency(components);
    for (uint32_t a = 0; a < components; a++) {
        for (uint32_t b = a + 1; b < components; b++) {
            if (edge_index[static_cast<size_t>(a) * components + b] >= 0) {
                adjacency[a].push_back(b);
                adjacency[b].push_back(a);
            }
        }
    }

    // BFS от каждой цели: при открытии узла v из u первый шаг v к цели — u
    // (u на один хоп ближе). O(components · (V + E)).
    path_next.assign(static_cast<size_t>(components) * components, -1);
    std::vector<char> visited(components);
    std::queue<uint32_t> frontier;
    for (uint32_t target = 0; target < components; target++) {
        visited.assign(components, 0);
        visited[target] = 1;
        frontier.push(target);
        while (!frontier.empty()) {
            const uint32_t u = frontier.front();
            frontier.pop();
            for (const uint32_t v : adjacency[u]) {
                if (visited[v]) {
                    continue;
                }
                visited[v] = 1;
                path_next[static_cast<size_t>(v) * components + target] = static_cast<int32_t>(u);
                frontier.push(v);
            }
        }
    }
}

void ComponentField::ensure_weighted_paths(
        const std::function<uint32_t(uint32_t, uint32_t)> &distance) {
    static std::mutex build_mutex;
    const std::lock_guard<std::mutex> lock(build_mutex);
    if (weighted_built || components == 0 || edges == 0) {
        return;
    }

    std::vector<std::vector<uint32_t>> component_doors(components);
    for (uint32_t e = 0; e < edges; e++) {
        component_doors[edge_comp_a[e]].push_back(e);
        component_doors[edge_comp_b[e]].push_back(e);
    }

    // Дистанции дверь→дверь внутри общей компоненты (реальные, walls-aware) —
    // считаются один раз; O(Σ doors(c)^2) вызовов distance.
    constexpr uint64_t kInf = std::numeric_limits<uint64_t>::max();
    std::vector<std::vector<std::pair<uint32_t, uint32_t>>> door_arcs(edges);
    for (uint32_t c = 0; c < components; c++) {
        const auto &doors = component_doors[c];
        for (size_t i = 0; i < doors.size(); i++) {
            for (size_t j = 0; j < doors.size(); j++) {
                if (i != j) {
                    const uint32_t w = distance(edge_portal[doors[i]], edge_portal[doors[j]]);
                    door_arcs[doors[i]].emplace_back(doors[j], w);
                }
            }
        }
    }

    // Per-source-компонента Дейкстра по дверям: seed = двери источника (цена =
    // representative→portal), метка first_door протаскивается по пути; для
    // цели b лучшая дверь-вход даёт first_door → path_next[a][b] = компонента
    // по другую сторону первой двери.
    std::vector<uint64_t> door_cost(edges);
    std::vector<int32_t> first_door(edges);
    using HeapItem = std::pair<uint64_t, uint32_t>;
    for (uint32_t source = 0; source < components; source++) {
        door_cost.assign(edges, kInf);
        first_door.assign(edges, -1);
        std::priority_queue<HeapItem, std::vector<HeapItem>, std::greater<HeapItem>> heap;
        for (const uint32_t door : component_doors[source]) {
            const uint64_t seed = distance(component_rep[source], edge_portal[door]);
            if (seed < door_cost[door]) {
                door_cost[door] = seed;
                first_door[door] = static_cast<int32_t>(door);
                heap.emplace(seed, door);
            }
        }
        while (!heap.empty()) {
            const auto [cost, door] = heap.top();
            heap.pop();
            if (cost > door_cost[door]) {
                continue;
            }
            for (const auto &[next_door, weight] : door_arcs[door]) {
                const uint64_t next_cost = cost + weight;
                if (next_cost < door_cost[next_door]) {
                    door_cost[next_door] = next_cost;
                    first_door[next_door] = first_door[door];
                    heap.emplace(next_cost, next_door);
                }
            }
        }
        for (uint32_t target = 0; target < components; target++) {
            if (target == source) {
                continue;
            }
            uint64_t best = kInf;
            int32_t best_first = -1;
            for (const uint32_t door : component_doors[target]) {
                if (door_cost[door] == kInf) {
                    continue;
                }
                const uint64_t total = door_cost[door] + distance(edge_portal[door], component_rep[target]);
                if (total < best) {
                    best = total;
                    best_first = first_door[door];
                }
            }
            if (best_first >= 0) {
                const int32_t across = (edge_comp_a[best_first] == static_cast<int32_t>(source))
                        ? edge_comp_b[best_first]
                        : edge_comp_a[best_first];
                path_next[static_cast<size_t>(source) * components + target] = across;
            }
        }
    }
    weighted_built = true;
}

ComponentField &get_component_field() {
    static ComponentField field;
    return field;
}

} // namespace straple
