#pragma once

#include <cstdint>


namespace straple {

namespace tfog_pibt {

// Тонкая обёртка над `straple::get_hm()`. Все остальные модули TFO-планировщика
// зовут эту функцию вместо своего lazy-BFS heuristic table — HM уже умеет
// делать row build лениво и параллельно (см. solution/src/environment/heuristic_matrix.hpp).
//
// `source_loc` и `target_loc` — 0-based индексы клеток (как в Environment::map).
// Берём фиксированную ориентацию EAST (0) — для эвристики PIBT/A* достаточно;
// HM Dial's Dijkstra по-всё-равно построен от 4 ориентаций корня (см.
// `build_row` в heuristic_matrix.cpp), и разница между min-of-4 и dir=0
// — это максимум 1 поворот, не критично.

// Заполнить кеш loc → graph_node (orient=EAST). Карта статична, поэтому вызов
// делается один раз из TfogPibtPlanner::initialize. Ускоряет hm_distance в
// ~3 раза за счёт замены `Position(...) + get_graph().get_node(...)` на одну
// индексацию массива.
void prime_graph_node_cache();

[[nodiscard]] int hm_distance(int source_loc, int target_loc);

}// namespace tfog_pibt

}// namespace straple
