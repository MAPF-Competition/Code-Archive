#include <environment/map_topology.hpp>

#include <environment/map.hpp>
#include <utils/assert.hpp>

#include <algorithm>


namespace straple {

namespace topology {

namespace {

constexpr int32_t kDirRow[4] = {0, 1, 0, -1};
constexpr int32_t kDirCol[4] = {1, 0, -1, 0};

// Свободный сосед клетки pos (1-based) в направлении dir; 0 — за границей/стена.
uint32_t free_neighbor(const Map &map, uint32_t pos, uint32_t dir) {
    const int32_t cols = static_cast<int32_t>(map.get_cols());
    const int32_t rows = static_cast<int32_t>(map.get_rows());
    const int32_t idx = static_cast<int32_t>(pos) - 1;
    const int32_t row = idx / cols + kDirRow[dir];
    const int32_t col = idx % cols + kDirCol[dir];
    if (row < 0 || row >= rows || col < 0 || col >= cols) {
        return 0u;
    }
    const uint32_t neighbor_pos = static_cast<uint32_t>(row * cols + col) + 1u;
    if (!map.is_free(neighbor_pos)) {
        return 0u;
    }
    return neighbor_pos;
}

} // namespace

std::vector<uint8_t> bridge_edges(const Map &map) {
    const uint32_t map_size = map.get_size();
    std::vector<uint8_t> bridges(map_size, 0u);
    std::vector<uint32_t> disc(map_size, 0u);
    std::vector<uint32_t> low(map_size, 0u);

    // Итеративный Tarjan-DFS: кадр = (клетка, родитель, следующий dir).
    // Grid — простой граф (одно ребро между парой клеток) → parent пропускаем
    // по id без учёта кратных рёбер.
    struct Frame {
        uint32_t cell;
        uint32_t parent;
        uint32_t next_dir;
    };
    std::vector<Frame> stack;
    uint32_t timer = 0u;

    auto mark_bridge = [&](uint32_t parent, uint32_t child) {
        const uint32_t cols = map.get_cols();
        // ±cols проверяем ПЕРВЫМИ: при cols==1 разность +1 совпадает с +cols,
        // и смежность может быть только вертикальной (SOUTH).
        if (child == parent + cols) {
            bridges[parent] |= 2u;        // parent → SOUTH
        } else if (parent == child + cols) {
            bridges[child] |= 2u;         // child → SOUTH (= то же ребро)
        } else if (child == parent + 1u) {
            bridges[parent] |= 1u;        // parent → EAST
        } else if (parent == child + 1u) {
            bridges[child] |= 1u;         // child → EAST
        }
    };

    for (uint32_t start = 1u; start < map_size; start++) {
        if (!map.is_free(start) || disc[start] != 0u) {
            continue;
        }
        timer++;
        disc[start] = timer;
        low[start] = timer;
        stack.push_back({start, 0u, 0u});
        while (!stack.empty()) {
            Frame &frame = stack.back();
            if (frame.next_dir < 4u) {
                const uint32_t dir = frame.next_dir;
                frame.next_dir++;
                const uint32_t to = free_neighbor(map, frame.cell, dir);
                if (to == 0u || to == frame.parent) {
                    continue;
                }
                if (disc[to] == 0u) {
                    timer++;
                    disc[to] = timer;
                    low[to] = timer;
                    stack.push_back({to, frame.cell, 0u});
                } else {
                    low[frame.cell] = std::min(low[frame.cell], disc[to]);
                }
            } else {
                const Frame finished = frame;
                stack.pop_back();
                if (finished.parent != 0u) {
                    low[finished.parent] =
                            std::min(low[finished.parent], low[finished.cell]);
                    if (low[finished.cell] > disc[finished.parent]) {
                        mark_bridge(finished.parent, finished.cell);
                    }
                }
            }
        }
    }
    return bridges;
}

namespace {

// Итеративный Tarjan-SCC по направленному графу «свободные соседи минус
// blocked_mask». Пишет component-id (1-based) в comp.
void strongly_connected_components(const Map &map,
                                   const std::vector<uint8_t> &blocked_mask,
                                   std::vector<uint32_t> &comp) {
    const uint32_t map_size = map.get_size();
    comp.assign(map_size, 0u);
    std::vector<uint32_t> index(map_size, 0u);
    std::vector<uint32_t> low(map_size, 0u);
    std::vector<uint8_t> on_stack(map_size, 0u);
    std::vector<uint32_t> scc_stack;

    struct Frame {
        uint32_t cell;
        uint32_t next_dir;
    };
    std::vector<Frame> call_stack;
    uint32_t timer = 0u;
    uint32_t comp_count = 0u;

    auto edge_allowed = [&](uint32_t from, uint32_t dir) -> bool {
        return ((blocked_mask[from] >> dir) & 1u) == 0u;
    };

    for (uint32_t start = 1u; start < map_size; start++) {
        if (!map.is_free(start) || index[start] != 0u) {
            continue;
        }
        timer++;
        index[start] = timer;
        low[start] = timer;
        scc_stack.push_back(start);
        on_stack[start] = 1u;
        call_stack.push_back({start, 0u});
        while (!call_stack.empty()) {
            Frame &frame = call_stack.back();
            if (frame.next_dir < 4u) {
                const uint32_t dir = frame.next_dir;
                frame.next_dir++;
                if (!edge_allowed(frame.cell, dir)) {
                    continue;
                }
                const uint32_t to = free_neighbor(map, frame.cell, dir);
                if (to == 0u) {
                    continue;
                }
                if (index[to] == 0u) {
                    timer++;
                    index[to] = timer;
                    low[to] = timer;
                    scc_stack.push_back(to);
                    on_stack[to] = 1u;
                    call_stack.push_back({to, 0u});
                } else if (on_stack[to] != 0u) {
                    low[frame.cell] = std::min(low[frame.cell], index[to]);
                }
            } else {
                const Frame finished = frame;
                call_stack.pop_back();
                if (!call_stack.empty()) {
                    low[call_stack.back().cell] =
                            std::min(low[call_stack.back().cell], low[finished.cell]);
                }
                if (low[finished.cell] == index[finished.cell]) {
                    comp_count++;
                    while (true) {
                        const uint32_t member = scc_stack.back();
                        scc_stack.pop_back();
                        on_stack[member] = 0u;
                        comp[member] = comp_count;
                        if (member == finished.cell) {
                            break;
                        }
                    }
                }
            }
        }
    }
}

} // namespace

std::vector<DirectedEdge> ers_filter_one_way(
        const Map &map,
        const std::vector<DirectedEdge> &candidate_blocks,
        const std::vector<uint8_t> &pre_blocked_mask) {
    const uint32_t map_size = map.get_size();
    ASSERT(pre_blocked_mask.empty() || pre_blocked_mask.size() == map_size,
           260, "pre_blocked_mask size mismatch");
    std::vector<uint8_t> blocked(map_size, 0u);
    if (pre_blocked_mask.size() == map_size) {
        blocked = pre_blocked_mask;
    }

    // Кандидаты, уже заблокированные pre-mask'ой, — no-op: не принимаем их
    // (иначе ERS мог бы «разблокировать» чужой блок при отбраковке).
    std::vector<DirectedEdge> pending;
    pending.reserve(candidate_blocks.size());
    for (const DirectedEdge &edge : candidate_blocks) {
        const uint32_t from = edge.first;
        const uint32_t dir = edge.second;
        if (from == 0u || from >= map_size || dir >= 4u || !map.is_free(from)) {
            continue;
        }
        if (((blocked[from] >> dir) & 1u) != 0u) {
            continue;
        }
        if (free_neighbor(map, from, dir) == 0u) {
            continue;
        }
        blocked[from] |= static_cast<uint8_t>(1u << dir);
        pending.push_back(edge);
    }

    std::vector<uint32_t> comp;
    bool changed = true;
    while (changed && !pending.empty()) {
        changed = false;
        strongly_connected_components(map, blocked, comp);
        std::vector<DirectedEdge> keep;
        keep.reserve(pending.size());
        for (const DirectedEdge &edge : pending) {
            const uint32_t from = edge.first;
            const uint32_t dir = edge.second;
            const uint32_t to = free_neighbor(map, from, dir);
            if (comp[from] != comp[to]) {
                // Блок рвёт сильную связность (from и to в разных SCC) —
                // возвращаем ребру двунаправленность.
                blocked[from] &= static_cast<uint8_t>(~(1u << dir));
                changed = true;
            } else {
                keep.push_back(edge);
            }
        }
        pending.swap(keep);
    }
    return pending;
}

} // namespace topology

} // namespace straple
