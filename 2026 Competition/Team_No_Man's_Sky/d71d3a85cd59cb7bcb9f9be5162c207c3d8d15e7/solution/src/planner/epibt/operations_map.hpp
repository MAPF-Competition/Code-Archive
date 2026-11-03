#pragma once

#include <environment/graph.hpp>
#include <planner/epibt/operations.hpp>

#include <tuple>


namespace straple {

// Глобального OperationsMap (предпосчитанной таблицы путей) больше НЕТ. EPIBT-
// семейство держит пути операций локально: EPIBTX — dense per-robot [r][op]
// (build в init_smart_dist_dp потоками), прочие планеры считают на лету.

// Считает пути (nodes/edges/poses) операции из узла. Единый источник: и для
// per-robot dense-стора EPIBTX, и для разовых oneshot_*_path.
[[nodiscard]] std::tuple<Path, Path, Path> compute_op_paths(uint32_t node, const Operation &operation);

// Разовый путь операции из произвольного узла — для редких НЕ-горячих запросов
// (stuck-F prev-узел, MSEPIBTX concept-node, прочие планеры). Возврат по ссылке в
// thread_local-кольцо: валиден, пока вызывающий держит ≤8 живых результатов
// ОДНОГО геттера разом. На горячем пути EPIBTX их НЕ использует (там dense).
[[nodiscard]] const Path &oneshot_nodes_path(uint32_t node, uint32_t operation);
[[nodiscard]] const Path &oneshot_edges_path(uint32_t node, uint32_t operation);
[[nodiscard]] const Path &oneshot_poses_path(uint32_t node, uint32_t operation);

} // namespace straple
