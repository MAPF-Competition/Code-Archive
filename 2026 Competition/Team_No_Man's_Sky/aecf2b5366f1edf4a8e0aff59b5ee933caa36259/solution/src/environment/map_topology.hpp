#pragma once

#include <cstdint>
#include <utility>
#include <vector>


namespace straple {

class Map;

// Топологический анализ 4-связного графа свободных клеток карты. Используется
// статическими GG-пассами (graph_guidance.cpp::apply_topology_passes):
// contraflow/vertex-delay (TFOG/CMPP), bridge-штраф (GG-03), ERS-safe one-way
// (MGGO GG-09). Всё preprocess-only, O(V+E).
//
// Конвенция направлений (как Position/TrafficFlow):
//   0=EAST (+col), 1=SOUTH (+row), 2=WEST (-col), 3=NORTH (-row).
// Клетки 1-based (pos = row·cols + col + 1), индекс 0 — sentinel.
namespace topology {

// Мосты (Tarjan, итеративный DFS): рёбра, удаление которых рвёт компоненту.
// Результат — битмаска на клетку в КАНОНИЧЕСКИХ направлениях:
//   бит 0 — ребро (cell → EAST-сосед) мост;
//   бит 1 — ребро (cell → SOUTH-сосед) мост.
// Ребро в WEST/NORTH-направлении смотреть у соседа (у него оно EAST/SOUTH).
// Размер = map.get_size().
[[nodiscard]] std::vector<uint8_t> bridge_edges(const Map &map);

// Направленное ребро кандидата на one-way блок: (from_cell 1-based, dir).
using DirectedEdge = std::pair<uint32_t, uint32_t>;

// Edge Reversal Search (MGGO-принцип, консервативный вариант): отфильтровать
// candidate_blocks так, чтобы после блокировки оставшихся направленный граф
// (все ходы между свободными соседями, МИНУС pre_blocked_mask, МИНУС принятые
// блоки) оставался strongly connected внутри каждой физической компоненты.
//
// Алгоритм: SCC (итеративный Tarjan) → кандидаты, у которых from и to попали в
// разные SCC, исключаются (их блок рвёт сильную связность) → повторять до
// неподвижной точки. Терминируется: каждый раунд исключает ≥1 кандидата, а
// граф со всеми исключёнными кандидатами = базовый (bidirectional, strongly
// connected по компонентам, если pre_blocked её не рвал заранее).
//
// pre_blocked_mask[cell] — битмаска направлений, уже заблокированных в GG
// (BLOCKED_WEIGHT из загруженного файла); пустой вектор = ничего не заблочено.
// Возвращает подмножество candidate_blocks, безопасное к применению.
[[nodiscard]] std::vector<DirectedEdge> ers_filter_one_way(
        const Map &map,
        const std::vector<DirectedEdge> &candidate_blocks,
        const std::vector<uint8_t> &pre_blocked_mask);

} // namespace topology

} // namespace straple
