#include <environment/heuristic_matrix.hpp>

#include <SharedEnv.h>
#include <States.h>
#include <Tasks.h>

#include <environment/action_model.hpp>
#include <environment/graph_guidance.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/movement_heatmap.hpp>
#include <environment/position.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/debug_log.hpp>
#include <utils/time.hpp>
#include <utils/tools.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <queue>
#include <random>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>


namespace straple {

namespace {

// 4-связный offset-вектор (E, S, W, N) — совпадает с DirectionType из
// action_model.hpp (EAST=+col, SOUTH=+row, WEST=-col, NORTH=-row). Один на
// все walls-only BFS/grow-циклы файла, чтобы порядок направлений правился в
// одном месте.
constexpr int32_t kDirRow[4] = {0, 1, 0, -1};
constexpr int32_t kDirCol[4] = {1, 0, -1, 0};

// Physical reachability BFS over walls only — игнорирует GraphGuidance
// (никаких BLOCKED_WEIGHT, никакой direction-aware логики). Возвращает
// per-cell bitmap размера map_size: true если из start_pos можно дойти до
// данной свободной клетки через 4-связных свободных соседей. Используется:
//
//  1) verify_all_reachable в build_row — отличить «GG над-блокирует» (cell
//     физически достижима, но HM Dijkstra её не достал) от «карта несвязная»
//     (cell вообще недостижима — это OK, не fail);
//  2) verify_agents_connected / verify_new_tasks_connected — проверка, что
//     все агенты и task locations лежат в наибольшей физической компоненте.
//
// 4-связность достаточна, потому что любой rotate-only путь не покидает
// клетку — если cell доступна геометрически (можно встать на неё), то и
// орбитально (с любой ориентации) тоже.
// Найти 1-based cell в крупнейшей физической компоненте walls-only графа.
// Возвращает 0 если нет ни одной свободной клетки. На single-component
// картах вернёт первую raster-valid cell (старое поведение pick_landmarks).
// На multi-component (iron: 47 компонент) — cell из главной 95.11%
// компоненты, что критично для ALT — landmark'и должны попасть в ту же
// компоненту, где живут агенты + tasks (связь которых обеспечивают
// verify_agents_connected / verify_new_tasks_connected).
uint32_t find_largest_component_first_cell(const Map &map) {
    const uint32_t rows = map.get_rows();
    const uint32_t cols = map.get_cols();
    const uint32_t map_size = static_cast<uint32_t>(map.get_size());

    std::vector<bool> visited(map_size, false);
    uint32_t best_cell = 0;
    uint32_t best_size = 0;

    for (uint32_t start = 1; start < map_size; start++) {
        if (visited[start]) {
            continue;
        }
        if (!map.is_free(start)) {
            visited[start] = true;
            continue;
        }
        std::queue<uint32_t> q;
        q.push(start);
        visited[start] = true;
        uint32_t size = 0;
        while (!q.empty()) {
            const uint32_t cur = q.front();
            q.pop();
            size++;
            const int32_t r = static_cast<int32_t>((cur - 1) / cols);
            const int32_t c = static_cast<int32_t>((cur - 1) % cols);
            for (uint32_t d = 0; d < 4; d++) {
                const int32_t nr = r + kDirRow[d];
                const int32_t nc = c + kDirCol[d];
                if (nr < 0 || nr >= static_cast<int32_t>(rows)) {
                    continue;
                }
                if (nc < 0 || nc >= static_cast<int32_t>(cols)) {
                    continue;
                }
                const uint32_t npos = static_cast<uint32_t>(nr) * cols
                                      + static_cast<uint32_t>(nc) + 1;
                if (visited[npos] || !map.is_free(npos)) {
                    continue;
                }
                visited[npos] = true;
                q.push(npos);
            }
        }
        if (size > best_size) {
            best_size = size;
            best_cell = start;
        }
    }
    return best_cell;
}

std::vector<bool> physical_bfs_reachable_cells(uint32_t start_pos, const Map &map) {
    const uint32_t rows = map.get_rows();
    const uint32_t cols = map.get_cols();
    const uint32_t map_size = static_cast<uint32_t>(map.get_size());
    std::vector<bool> reachable(map_size, false);
    if (start_pos == 0 || start_pos >= map_size || !map.is_free(start_pos)) {
        return reachable;
    }
    std::queue<uint32_t> q;
    reachable[start_pos] = true;
    q.push(start_pos);
    while (!q.empty()) {
        const uint32_t pos = q.front();
        q.pop();
        const int32_t r = static_cast<int32_t>((pos - 1) / cols);
        const int32_t c = static_cast<int32_t>((pos - 1) % cols);
        for (uint32_t d = 0; d < 4; d++) {
            const int32_t nr = r + kDirRow[d];
            const int32_t nc = c + kDirCol[d];
            if (nr < 0 || nr >= static_cast<int32_t>(rows)) {
                continue;
            }
            if (nc < 0 || nc >= static_cast<int32_t>(cols)) {
                continue;
            }
            const uint32_t npos = static_cast<uint32_t>(nr) * cols
                                  + static_cast<uint32_t>(nc) + 1;
            if (!map.is_free(npos)) {
                continue;
            }
            if (reachable[npos]) {
                continue;
            }
            reachable[npos] = true;
            q.push(npos);
        }
    }
    return reachable;
}

} // namespace

// ---------------------------------------------------------------------------
// HeuristicMatrix — construction
// ---------------------------------------------------------------------------

HeuristicMatrix::HeuristicMatrix(const Graph &graph, Kind kind, uint32_t landmark_hint)
    : kind_(kind),
      graph_(&graph) {
    if (kind_ == Kind::Manhattan) {
        // Манхэттен не строит матрицу и не считает max_weight_ — get()
        // работает по координатам клеток, без обращения к графу рёбер.
        return;
    }
    max_weight_ = compute_max_weight(graph);
    stride_ = graph.get_nodes_size();
    matrix_size_ = static_cast<uint32_t>(get_map().get_size());

    // pos_to_row_ — общий компактный индекс для всех matrix-режимов.
    // pos_to_row_[pos] ∈ [1, F] для свободных клеток, 0 для стен/невалидных.
    // Нулевая строка везде остаётся sentinel'ом «нет данных» (Precomputed —
    // kInvalidDist; Lazy — empty vector; ALT — kInvalidDist), на её
    // прочитывание ловит ASSERT(row != 0) в Debug.
    // Размер таблицы matrix_size_ × 4B пренебрежим (orz: 3.7 MiB, iron: 13 MiB).
    pos_to_row_.assign(matrix_size_, 0u);
    {
        uint32_t next_row = 1;
        for (uint32_t pos = 1; pos < matrix_size_; pos++) {
            if (Position(pos, 0).is_valid()) {
                pos_to_row_[pos] = next_row++;
            }
        }
        free_cells_count_ = next_row - 1;  // F
    }
    const uint32_t total_rows = free_cells_count_ + 1;  // +1 за нулевой sentinel

    if (kind_ == Kind::Precomputed) {
        // Half-nodes (GAME/orz): хранить только узлы чётных (r+c) клеток —
        // 74.7 → 37.4 ГБ под 64 ГБ eval-RAM, восстановление нечётных ТОЧНОЕ
        // (см. precomputed_half_reconstruct). Прочие карты — полный storage.
        // LORR_HM_PRECOMPUTED_HALF_FORCE=1 — на любой Precomputed-карте
        // (env-only, отладка/ASSERT-сверка реконструкции на малых картах).
        const char *half_force_env = std::getenv("LORR_HM_PRECOMPUTED_HALF_FORCE");
        const bool half_force = (half_force_env != nullptr && half_force_env[0] == '1');
        precomputed_half_ = half_force
                || (get_config().heuristic_matrix.precomputed_half_nodes
                    && get_map_type() == MapType::GAME);
        if (precomputed_half_) {
            build_precomputed_half_tables();
            matrix_flat_.assign(
                    static_cast<size_t>(total_rows) * precomputed_half_stride_,
                    static_cast<uint16_t>(kInvalidDist));
            DEBUG_LOG("[HM] Precomputed HALF-nodes: узлов ", precomputed_half_stride_ - 1,
                      " из ", stride_ - 1, ", матрица ~",
                      ((static_cast<uint64_t>(total_rows) * precomputed_half_stride_ * 2)
                       >> 30),
                      " GiB (полная была ~",
                      ((static_cast<uint64_t>(total_rows) * stride_ * 2) >> 30), " GiB)");
            std::atomic<uint32_t> next_pos{1};
            launch_threads(get_config().threads, [&](uint32_t /*thr*/) {
                std::vector<uint16_t> full_scratch(stride_);
                while (true) {
                    const uint32_t pos = next_pos.fetch_add(1, std::memory_order_relaxed);
                    if (pos >= matrix_size_) {
                        break;
                    }
                    const uint32_t row = pos_to_row_[pos];
                    if (row == 0) {
                        continue;
                    }
                    build_row(pos, *graph_, max_weight_, full_scratch.data());
                    uint16_t *row_dists = &matrix_flat_[
                            static_cast<size_t>(row) * precomputed_half_stride_];
                    for (uint32_t half = 1; half < precomputed_half_stride_; half++) {
                        row_dists[half] = full_scratch[precomputed_half_node_[half]];
                    }
#ifdef LORR_ENABLE_ASSERT
                    verify_precomputed_half_row(row_dists, full_scratch.data(), pos);
#endif
                }
            });
        } else {
            // Плоский storage: одна аллокация ((F+1) × stride_) uint16_t только
            // для валидных клеток — на разреженных картах (orz900d: 90% стен)
            // экономит ×10 памяти vs наивное (matrix_size_ × stride_).
            // См. todo.md §1.4.2.
            matrix_flat_.assign(static_cast<size_t>(total_rows) * stride_,
                                static_cast<uint16_t>(kInvalidDist));

            // Work-stealing вместо stride: atomic_fetch_add даёт каждому потоку
            // следующий доступный pos. Это балансирует нагрузку когда build_row
            // имеет неравномерную сложность (open areas быстро, узкие коридоры
            // медленно — на random64 / maze разница до ×2). См. todo.md §1.4.2.
            std::atomic<uint32_t> next_pos{1};
            launch_threads(get_config().threads, [&](uint32_t /*thr*/) {
                while (true) {
                    const uint32_t pos = next_pos.fetch_add(1, std::memory_order_relaxed);
                    if (pos >= matrix_size_) {
                        break;
                    }
                    const uint32_t row = pos_to_row_[pos];
                    if (row != 0) {
                        build_row(pos, *graph_, max_weight_,
                                  &matrix_flat_[static_cast<size_t>(row) * stride_]);
                    }
                }
            });
        }
    } else if (kind_ == Kind::Lazy) {
        // Kind::Lazy: matrix_ держит vector-per-row, индексирован компактно
        // pos_to_row_ → row ∈ [1, F]. Освобождение per-row через
        // std::vector<>().swap(matrix_[row]). Rows строятся лениво в
        // sync_targets / add_target.
        matrix_.resize(total_rows);
    } else if (kind_ == Kind::AgentBall) {
        // Kind::AgentBall: per-row owning atomic-указатель на РАСТУЩЕЕ поле BallRow
        // (лениво аллоцируется + append-only доливается в recompute_agent_balls). std::atomic
        // не movable → строим вектор нужного размера и обнуляем.
        agent_ball_rows_ = std::vector<std::atomic<BallRow*>>(total_rows);
        for (auto &slot : agent_ball_rows_) {
            slot.store(nullptr, std::memory_order_relaxed);
        }
        agent_ball_radius_ = get_config().heuristic_matrix.agent_ball_radius;
        agent_ball_block_fallback_ = get_config().heuristic_matrix.agent_ball_block_fallback;
        agent_ball_field_capacity_ = []() -> uint32_t {
            const char *cap_env = std::getenv("LORR_HM_AGENT_BALL_FIELD_CAP");
            const long requested = (cap_env != nullptr && cap_env[0] != '\0')
                    ? std::max<long>(64, std::atol(cap_env))
                    : (1L << 16);
            uint32_t capacity = 64u;
            while (static_cast<long>(capacity) < requested) {
                capacity <<= 1u;
            }
            return capacity;
        }();
        DEBUG_LOG("[HM] AgentBall backend (persistent append-only поле): шар радиуса ",
                  agent_ball_radius_, ", ёмкость поля цели ", agent_ball_field_capacity_,
                  " слотов, пересчёт в препроцессинге планировщика (F=", free_cells_count_,
                  ", stride=", stride_, ", block_fallback=", agent_ball_block_fallback_, ")");
    } else if (kind_ == Kind::GoalRows) {
        // Kind::GoalRows: per-row owning atomic-указатель на полную per-cell строку
        // цели. std::atomic не movable → строим вектор нужного размера и обнуляем.
        goal_rows_ = std::vector<std::atomic<const uint16_t *>>(total_rows);
        for (auto &slot : goal_rows_) {
            slot.store(nullptr, std::memory_order_relaxed);
        }
        goal_rows_max_ = std::max<uint32_t>(1u, get_config().heuristic_matrix.goal_rows_max);
        goal_rows_build_ms_ = get_config().heuristic_matrix.goal_rows_build_ms;
        goal_rows_dhm_lambda_ = get_config().heuristic_matrix.goal_rows_dhm_lambda;
        goal_rows_dhm_scale_ = get_config().heuristic_matrix.goal_rows_dhm_scale;
        goal_rows_refresh_batch_ = get_config().heuristic_matrix.goal_rows_refresh_batch;
        goal_rows_gg_weights_ = get_config().heuristic_matrix.goal_rows_gg_weights;
        // directed (per-node) режим — только GAME (orz900d): строка строится
        // через build_row (backward Dijkstra по узлам, direction+weight-aware),
        // а не по pred_mask move-BFS. На iron per-node = 177 ГБ, поэтому гейт по
        // GAME. pred_mask ниже directed'ом не используется, но строится (дёшев,
        // ~1 МБ) — оставлен ради минимального diff и per-cell-совместимости.
        goal_rows_directed_ = get_config().heuristic_matrix.goal_rows_directed
                && get_map_type() == MapType::GAME;
        // pred_mask: направленный cell-граф, извлечённый из Graph один раз.
        // Graph уже уважает GG one-way (BLOCKED_WEIGHT дропает FW-ребро), поэтому
        // просто спрашиваем to_node по FORWARD у каждой (клетка, ориентация).
        goal_rows_pred_mask_.assign(matrix_size_, 0u);
        // GoalRows-GG: вместе с маской снимаем вес каждого FW-ребра из GG →
        // edge_cost[forward_pos·4+dir] (cost входа в forward_pos по dir).
        if (goal_rows_gg_weights_) {
            goal_rows_edge_cost_.assign(
                    static_cast<size_t>(matrix_size_) * DIRECTIONS_NUM, 0u);
        }
        const uint32_t forward_action = static_cast<uint32_t>(ActionType::FORWARD);
        for (uint32_t pos = 1; pos < matrix_size_; pos++) {
            if (pos_to_row_[pos] == 0) {
                continue;
            }
            for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                const uint32_t node = graph.get_node(pos, dir);
                if (node == 0) {
                    continue;
                }
                const uint32_t forward_node = graph.get_to_node(node, forward_action);
                if (forward_node == 0) {
                    continue;
                }
                const uint32_t forward_pos = graph.get_pos(forward_node).get_pos();
                goal_rows_pred_mask_[forward_pos] |= static_cast<uint8_t>(1u << dir);
                if (goal_rows_gg_weights_) {
                    const uint32_t edge_weight = graph.get_weight(node, forward_action);
                    const uint16_t cost = static_cast<uint16_t>(
                            std::min<uint32_t>(std::max<uint32_t>(edge_weight, 1u), 4096u));
                    goal_rows_edge_cost_[static_cast<size_t>(forward_pos)
                            * DIRECTIONS_NUM + dir] = cost;
                    goal_rows_edge_max_cost_ =
                            std::max<uint32_t>(goal_rows_edge_max_cost_, cost);
                }
            }
        }
        uint64_t directed_edges = 0;
        for (uint32_t pos = 1; pos < matrix_size_; pos++) {
            directed_edges += static_cast<uint64_t>(__builtin_popcount(goal_rows_pred_mask_[pos]));
        }
        goal_rows_gg_cost_active_ = goal_rows_gg_weights_ && goal_rows_edge_max_cost_ > 1u;
        // Half-решётка: только per-cell режим (directed индексирует source_node
        // напрямую) и только при выключенном DHM (λ>0 вшивает в build penalty-
        // снапшот heatmap'а, недоступный lookup'у → Беллман-восстановление
        // разошлось бы со строкой).
        goal_rows_half_ = get_config().heuristic_matrix.goal_rows_half
                && !goal_rows_directed_ && goal_rows_dhm_lambda_ <= 0.0;
        if (goal_rows_half_) {
            const uint32_t cols = static_cast<uint32_t>(get_map().get_cols());
            pos_to_half_row_.assign(matrix_size_, 0u);
            goal_rows_half_source_row_.clear();
            goal_rows_half_source_row_.reserve(free_cells_count_ / 2 + 2);
            goal_rows_half_source_row_.push_back(0);
            for (uint32_t pos = 1; pos < matrix_size_; pos++) {
                if (pos_to_row_[pos] == 0) {
                    continue;
                }
                const uint32_t row = (pos - 1) / cols;
                const uint32_t col = (pos - 1) % cols;
                if (((row + col) & 1u) == 0u) {
                    pos_to_half_row_[pos] =
                            static_cast<uint32_t>(goal_rows_half_source_row_.size());
                    goal_rows_half_source_row_.push_back(pos_to_row_[pos]);
                }
            }
            goal_rows_half_count_ =
                    static_cast<uint32_t>(goal_rows_half_source_row_.size()) - 1u;
        }
        // BG-билдер: пул спит на cv, prepare будит его свежим pending.
        // DHM (λ>0) несовместим: penalty-снапшот heatmap'а публикуется при
        // idle worker, фоновая стройка читала бы его конкурентно.
        goal_rows_bg_builder_ = get_config().heuristic_matrix.goal_rows_bg_builder
                && goal_rows_dhm_lambda_ <= 0.0;
        if (goal_rows_bg_builder_) {
            const uint32_t configured_bg_threads =
                    get_config().heuristic_matrix.goal_rows_bg_threads;
            goal_rows_bg_threads_ = configured_bg_threads > 0
                    ? configured_bg_threads
                    : std::max<uint32_t>(1u, get_config().threads);
            goal_rows_bg_pool_.reserve(goal_rows_bg_threads_);
            for (uint32_t i = 0; i < goal_rows_bg_threads_; i++) {
                goal_rows_bg_pool_.emplace_back([this] {
                    goal_rows_bg_worker_loop();
                });
            }
        }
        const uint64_t row_words = goal_rows_payload_len();
        DEBUG_LOG("[HM] GoalRows backend",
                  goal_rows_directed_ ? " (DIRECTED per-node, build_row)"
                                      : (goal_rows_half_ ? " (per-cell move-BFS, HALF-решётка)"
                                                         : " (per-cell move-BFS)"),
                  ": F=", free_cells_count_,
                  goal_rows_half_ ? ", чётных клеток " : "",
                  goal_rows_half_ ? std::to_string(goal_rows_half_count_) : std::string(),
                  ", строка ", (row_words * 2) >> 20,
                  " MiB, направленных cell-рёбер ", directed_edges,
                  ", cap ", goal_rows_max_, " строк ≈ ",
                  (static_cast<uint64_t>(goal_rows_max_) * row_words * 2) >> 30,
                  " GiB max, build-бюджет ", goal_rows_build_ms_, " ms/sync",
                  goal_rows_bg_builder_ ? ", BG-билдер " : "",
                  goal_rows_bg_builder_ ? std::to_string(goal_rows_bg_threads_) : std::string(),
                  goal_rows_bg_builder_ ? " потоков" : "", ")");
    } else if (kind_ == Kind::TargetAStar) {
        // Kind::TargetAStar: per-row owning atomic-указатель на heap-карту пройденных
        // backward-A* узлов (RCU-публикация в sync_targets_astar). std::atomic не
        // movable → строим вектор нужного размера и обнуляем.
        astar_rows_ = std::vector<std::atomic<AstarRow*>>(total_rows);
        for (auto &slot : astar_rows_) {
            slot.store(nullptr, std::memory_order_relaxed);
        }
        DEBUG_LOG("[HM] TargetAStar backend: bounded backward-A* per active target "
                  "(F=", free_cells_count_, ", stride=", stride_, ")");
    } else if (kind_ == Kind::ALT) {
        // Kind::ALT: K landmark'ов + K rows uint16_t размера stride_.
        // Building:
        //   1. pick_landmarks(K) — farthest-point sampling: K × BFS + K × O(F) scan.
        //   2. Для каждого landmark l: build_row(l, *) → landmark_dists_[li].
        //   3. landmark_target_min_dist_[li][row] = min по 4 dir'ам node-to-l dist,
        //      где row = pos_to_row_[cell] — компактный индекс по F валидным
        //      клеткам. О(F) post-process на каждый landmark.
        const uint32_t k = std::max<uint32_t>(1, get_config().heuristic_matrix.alt_landmarks);
        const uint32_t cols = static_cast<uint32_t>(get_map().get_cols());
        landmarks_ = pick_landmarks(*graph_, matrix_size_, cols, k, max_weight_, landmark_hint);
        const uint32_t k_actual = static_cast<uint32_t>(landmarks_.size());

        landmark_dists_.assign(k_actual, std::vector<uint16_t>(stride_, static_cast<uint16_t>(kInvalidDist)));
        landmark_target_min_dist_.assign(k_actual, std::vector<uint16_t>(total_rows, static_cast<uint16_t>(kInvalidDist)));

        DEBUG_LOG("[HM] ALT: building ", k_actual, " landmark-rows on iron-class map (F=",
                  ((stride_ - 1) / 4), ", stride=", stride_, ", ",
                  ((static_cast<uint64_t>(k_actual) * stride_ * 2) >> 20), " MiB total)");

        std::atomic<uint32_t> next_li{0};
        launch_threads(get_config().threads, [&](uint32_t /*thr*/) {
            while (true) {
                const uint32_t li = next_li.fetch_add(1, std::memory_order_relaxed);
                if (li >= k_actual) {
                    break;
                }
                const uint32_t l_cell = landmarks_[li];
                build_row(l_cell, *graph_, max_weight_, landmark_dists_[li].data());

                // Post-process: для каждой клетки cell найти min по 4 ориентациям
                // dist(node(cell, dir) → landmark_l). Используем как target-side
                // оценку в get(): get(src_node, tgt_pos) = max_l |dist(src,l) − dist(tgt_min,l)|.
                auto &min_row = landmark_target_min_dist_[li];
                for (uint32_t cell = 1; cell < matrix_size_; cell++) {
                    const uint32_t row = pos_to_row_[cell];
                    if (row == 0) {
                        continue;
                    }
                    uint32_t best = kInvalidDist;
                    for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                        const uint32_t node = graph_->get_node(Position(cell, dir));
                        if (node == 0) {
                            continue;
                        }
                        const uint32_t d = static_cast<uint32_t>(landmark_dists_[li][node]);
                        if (d < best) {
                            best = d;
                        }
                    }
                    min_row[row] = static_cast<uint16_t>(best);
                }
            }
        });
    } else if (kind_ != Kind::BlockPDB) {
        // Kind, не обработанный ветками выше и не BlockPDB (напр. неизвестный) —
        // ошибка конфигурации. Kind::Manhattan build-free (get() считает на лету).
        ASSERT(false, 186, "unknown HM kind");
    }

    // block_dist_ строим для BlockPDB (основной iron-backend) И для AgentBall+PDB
    // (agent_ball_block_fallback_ — far-field пришивка вне шара, block_pdb_estimate).
    // Тело билда — единожды, общее. Индентация прежняя (было в else-if BlockPDB, стало в
    // отдельном if — тот же уровень внутри конструктора). AgentBall-ветка выше уже
    // выделила agent_ball_rows_ и выставила agent_ball_block_fallback_.
    if (kind_ == Kind::BlockPDB
        || (kind_ == Kind::AgentBall && agent_ball_block_fallback_)) {
        // BlockPDB: precomputed walls-only distance матрица между блоками
        // 16×16 клеток. Один раз: для каждого блока A multi-source BFS из
        // всех free cells блока даёт dist_from_A[any cell]. Для каждого
        // блока B берём min over (b ∈ B free) → block_dist_[A][B]. Параллелим.
        //
        // Iron 1800×1912 cells / 16 = 113×120 = 13560 blocks. Матрица u16
        // = 13560² × 2B = 368 MB. Preprocess: 13560 BFS × O(F=2.2M) walls-
        // only = 30G ops; на 30 cores ~5-15 sec wall.
        //
        // На warehouse 500×140 → 32×9 = 288 blocks, матрица 165 KB (тривиально).

        const Map &map = get_map();
        const uint32_t rows = map.get_rows();
        const uint32_t cols = map.get_cols();
        block_rotation_aware_ = get_config().heuristic_matrix.blockpdb_rotation_aware;
        cluster_mode_ = get_config().heuristic_matrix.cluster_pdb;
        const bool compact_grow = get_config().heuristic_matrix.cluster_compact_grow;

        // Directed BlockPDB (ЭКСПЕРИМЕНТ, default OFF): block_dist считается по
        // НАПРАВЛЕННОМУ графу — BFS обходит только незаблокированные в GG FW-рёбра,
        // хранилище становится полной асимметричной матрицей N². Мотивация: на iron
        // BlockPDB — walls-only (direction-blind), а movement (Graph) уважает GG
        // one-way → агент прёт в проход, заблокированный в его направлении (FW
        // invalid → танцует у устья, не обходит). НО: асимметричная N² при точных
        // кластерах (size=10, ~234K) = 104 GB, поэтому directed вынужден брать
        // крупные кластеры (size=128), а iron ЭКСТРЕМАЛЬНО чувствителен к их размеру
        // → эвристика грубеет, throughput падает сильнее, чем выигрывает от
        // направленности (iron 10k A/B 2026-07-06: directed −63%, см.
        // readme/heuristics/results.md). Оставлено под env как каркас для будущих
        // идей (partition-directed / soft-one-way). Default OFF (env unset или 0) →
        // прежний симметричный build байт-в-байт. Включение: LORR_HM_BLOCKPDB_DIRECTED=1.
        {
            const char *dir_env = std::getenv("LORR_HM_BLOCKPDB_DIRECTED");
            blockpdb_directed_ = (dir_env != nullptr && dir_env[0] == '1');
            if (blockpdb_directed_) {
                // Rotation-aware несовместим с directed build — выключаем.
                block_rotation_aware_ = false;
            }
        }

        // Разбиение свободных клеток. block_cells[part_id] = клетки части.
        std::vector<std::vector<uint32_t>> block_cells;
        if (cluster_mode_) {
            // ClusterPDB: BFS-выращенные кластеры (≤ cluster_size клеток каждый,
            // 4-связно по свободным). Кластеры уважают стены → компактны по ПУТИ.
            // Directed: крупнее кластеры, чтобы асимметричная N² матрица влезла
            // (env LORR_HM_BLOCKPDB_DIRECTED_CLUSTER, default 128 → ~17K кластеров
            // на iron, N²≈580 MB). Симметричный флагман — прежний cluster_size.
            uint32_t cluster_size =
                    std::max<uint32_t>(2u, get_config().heuristic_matrix.cluster_size);
            if (blockpdb_directed_) {
                const char *dc = std::getenv("LORR_HM_BLOCKPDB_DIRECTED_CLUSTER");
                const int n = (dc != nullptr && dc[0] != '\0') ? std::atoi(dc) : 128;
                cluster_size = std::max<uint32_t>(cluster_size,
                        (n < 2) ? 128u : static_cast<uint32_t>(n));
            }
            constexpr uint32_t kNoCluster = std::numeric_limits<uint32_t>::max();
            cell_cluster_.assign(matrix_size_, kNoCluster);
            if (!compact_grow) {
                std::queue<uint32_t> grow_q;
                for (uint32_t seed = 1; seed < matrix_size_; seed++) {
                    if (!map.is_free(seed) || cell_cluster_[seed] != kNoCluster) {
                        continue;
                    }
                    const uint32_t cid = static_cast<uint32_t>(block_cells.size());
                    block_cells.emplace_back();
                    cell_cluster_[seed] = cid;
                    block_cells[cid].push_back(seed);
                    grow_q.push(seed);
                    while (!grow_q.empty() && block_cells[cid].size() < cluster_size) {
                        const uint32_t pos = grow_q.front();
                        grow_q.pop();
                        const int32_t r = static_cast<int32_t>((pos - 1) / cols);
                        const int32_t c = static_cast<int32_t>((pos - 1) % cols);
                        for (uint32_t d = 0; d < 4 && block_cells[cid].size() < cluster_size; d++) {
                            const int32_t nr = r + kDirRow[d];
                            const int32_t nc = c + kDirCol[d];
                            if (nr < 0 || nr >= static_cast<int32_t>(rows)
                                || nc < 0 || nc >= static_cast<int32_t>(cols)) {
                                continue;
                            }
                            const uint32_t npos = static_cast<uint32_t>(nr) * cols
                                                  + static_cast<uint32_t>(nc) + 1;
                            if (map.is_free(npos) && cell_cluster_[npos] == kNoCluster) {
                                cell_cluster_[npos] = cid;
                                block_cells[cid].push_back(npos);
                                grow_q.push(npos);
                            }
                        }
                    }
                    while (!grow_q.empty()) {
                        grow_q.pop();
                    }
                }
            } else {
                // Компактный grow: claim'им клетку фронтира, ближайшую к ТЕКУЩЕМУ
                // центроиду кластера (min-heap по dist² до центроида), а не FIFO.
                // Минимизирует диаметр → tighter block_dist (slack ≤ diam(A)+diam(B)).
                // Claim при POP (не при push): дубликаты в куче (клетка — сосед двух
                // claim'нутых) отсеиваются проверкой cell_cluster_ != kNoCluster.
                // Ключ считается по центроиду на момент push (stale-key допустим —
                // это priority-сигнал, не метрика; кластеры малы ≤ cluster_size).
                using FrontierEntry = std::pair<double, uint32_t>;
                std::priority_queue<FrontierEntry, std::vector<FrontierEntry>,
                                    std::greater<FrontierEntry>> frontier;
                int64_t sum_r = 0;
                int64_t sum_c = 0;
                uint32_t cnt = 0;
                const auto push_free_neighbors = [&](uint32_t pos) {
                    const int32_t r = static_cast<int32_t>((pos - 1) / cols);
                    const int32_t c = static_cast<int32_t>((pos - 1) % cols);
                    const double cx = static_cast<double>(sum_r) / cnt;
                    const double cy = static_cast<double>(sum_c) / cnt;
                    for (uint32_t d = 0; d < 4; d++) {
                        const int32_t nr = r + kDirRow[d];
                        const int32_t nc = c + kDirCol[d];
                        if (nr < 0 || nr >= static_cast<int32_t>(rows)
                            || nc < 0 || nc >= static_cast<int32_t>(cols)) {
                            continue;
                        }
                        const uint32_t npos = static_cast<uint32_t>(nr) * cols
                                              + static_cast<uint32_t>(nc) + 1;
                        if (map.is_free(npos) && cell_cluster_[npos] == kNoCluster) {
                            const double ddr = static_cast<double>(nr) - cx;
                            const double ddc = static_cast<double>(nc) - cy;
                            frontier.emplace(ddr * ddr + ddc * ddc, npos);
                        }
                    }
                };
                for (uint32_t seed = 1; seed < matrix_size_; seed++) {
                    if (!map.is_free(seed) || cell_cluster_[seed] != kNoCluster) {
                        continue;
                    }
                    const uint32_t cid = static_cast<uint32_t>(block_cells.size());
                    block_cells.emplace_back();
                    cell_cluster_[seed] = cid;
                    block_cells[cid].push_back(seed);
                    sum_r = static_cast<int64_t>((seed - 1) / cols);
                    sum_c = static_cast<int64_t>((seed - 1) % cols);
                    cnt = 1;
                    push_free_neighbors(seed);
                    while (!frontier.empty()
                           && block_cells[cid].size() < cluster_size) {
                        const uint32_t pos = frontier.top().second;
                        frontier.pop();
                        if (cell_cluster_[pos] != kNoCluster) {
                            continue;
                        }
                        cell_cluster_[pos] = cid;
                        block_cells[cid].push_back(pos);
                        sum_r += static_cast<int64_t>((pos - 1) / cols);
                        sum_c += static_cast<int64_t>((pos - 1) % cols);
                        cnt++;
                        push_free_neighbors(pos);
                    }
                    while (!frontier.empty()) {
                        frontier.pop();
                    }
                }
            }
            num_blocks_ = static_cast<uint32_t>(block_cells.size());
            num_block_rows_ = 0;
            num_block_cols_ = 0;
            block_size_ = cluster_size;  // только для информативной печати
        } else {
            // Геометрические блоки block_size_ × block_size_. Rotation-aware берёт
            // свой (крупнее) block_size; grid — мелкий configured_block_size().
            if (block_rotation_aware_) {
                const uint32_t rbs = get_config().heuristic_matrix.blockpdb_rotation_block_size;
                block_size_ = (rbs < 2u) ? 2u : (rbs > 64u ? 64u : rbs);
            } else {
                block_size_ = configured_block_size();
            }
            num_block_rows_ = (rows + block_size_ - 1) / block_size_;
            num_block_cols_ = (cols + block_size_ - 1) / block_size_;
            num_blocks_ = num_block_rows_ * num_block_cols_;
            block_cells.assign(num_blocks_, {});
            for (uint32_t pos = 1; pos < matrix_size_; pos++) {
                if (!map.is_free(pos)) {
                    continue;
                }
                const uint32_t r = (pos - 1) / cols;
                const uint32_t c = (pos - 1) % cols;
                const uint32_t bid = (r / block_size_) * num_block_cols_ + (c / block_size_);
                block_cells[bid].push_back(pos);
            }
        }

        // Хранилище: directed → полная N² (асимметрия); иначе треугольник
        // N*(N+1)/2 (симметрия walls-only dist).
        const uint64_t block_dist_entries = blockpdb_directed_
                ? static_cast<uint64_t>(num_blocks_) * num_blocks_
                : static_cast<uint64_t>(num_blocks_) * (num_blocks_ + 1u) / 2u;
        const uint64_t block_dist_bytes = block_dist_entries * sizeof(uint16_t);
        const char *const layout = blockpdb_directed_ ? "N² directed" : "треугольник";
        if (cluster_mode_) {
            DEBUG_LOG("[HM] ClusterPDB: ", num_blocks_, " кластеров (target size=",
                      block_size_, ", ", (block_dist_bytes >> 20),
                      " MiB ", layout, (compact_grow ? ", COMPACT-GROW" : ""),
                      ")");
        } else {
            DEBUG_LOG("[HM] BlockPDB: building dist matrix on ", num_block_rows_,
                      "×", num_block_cols_, " = ", num_blocks_,
                      " blocks (block_size=", block_size_, ", ",
                      (block_dist_bytes >> 20), " MiB total, ", layout,
                      (block_rotation_aware_ ? ", ROTATION-AWARE" : ""), ")");
        }

        block_dist_.assign(static_cast<size_t>(block_dist_entries),
                           static_cast<uint16_t>(kInvalidDist));

        const auto build_start = std::chrono::steady_clock::now();
        std::atomic<uint32_t> next_block{0};
        std::atomic<uint32_t> nonempty_blocks_processed{0};
        // block_dist_ строится ВСЕГДА как grid min-over-pairs (walls-only BFS) —
        // wall-aware admissible нижняя граница ХОДОВ. rotation-aware режим (флаг)
        // добавляет повороты в get() сверху (L-поворот), НЕ меняя build:
        // rep-to-rep build отвергнут (iron −66%: либо over-estimate ломал scheduler,
        // либо admissible bd−c2r−c2r схлопывался в wall-blind manhattan).
        launch_threads(get_config().threads, [&](uint32_t /*thr*/) {
            std::vector<uint16_t> dist_from_A(matrix_size_,
                                              static_cast<uint16_t>(kInvalidDist));
            std::queue<uint32_t> q;

            while (true) {
                const uint32_t A = next_block.fetch_add(1, std::memory_order_relaxed);
                if (A >= num_blocks_) {
                    break;
                }
                if (block_cells[A].empty()) {
                    continue;
                }

                std::fill(dist_from_A.begin(), dist_from_A.end(),
                          static_cast<uint16_t>(kInvalidDist));
                for (uint32_t seed : block_cells[A]) {
                    dist_from_A[seed] = 0;
                    q.push(seed);
                }

                while (!q.empty()) {
                    const uint32_t pos = q.front();
                    q.pop();
                    const uint32_t cur_d = dist_from_A[pos];
                    ASSERT(cur_d + 1 < kInvalidDist, 198,
                           "BlockPDB BFS dist overflow uint16 — extend dist_from_A/block_dist_ to uint32_t");
                    const uint16_t d_next = static_cast<uint16_t>(cur_d + 1);
                    const int32_t r = static_cast<int32_t>((pos - 1) / cols);
                    const int32_t c = static_cast<int32_t>((pos - 1) % cols);
                    for (uint32_t d = 0; d < 4; d++) {
                        const int32_t nr = r + kDirRow[d];
                        const int32_t nc = c + kDirCol[d];
                        if (nr < 0 || nr >= static_cast<int32_t>(rows)) {
                            continue;
                        }
                        if (nc < 0 || nc >= static_cast<int32_t>(cols)) {
                            continue;
                        }
                        const uint32_t npos = static_cast<uint32_t>(nr) * cols
                                              + static_cast<uint32_t>(nc) + 1;
                        if (!map.is_free(npos)) {
                            continue;
                        }
                        // Directed: FW из pos в направлении d заблокирован в GG
                        // (one-way) → ребра нет, как в Graph::Graph (graph.cpp).
                        // dist_from_A становится направленной дистанцией ИЗ блока A.
                        if (blockpdb_directed_
                            && get_gg().get(Position(pos, d),
                                            static_cast<uint32_t>(ActionType::FORWARD))
                                       == BLOCKED_WEIGHT) {
                            continue;
                        }
                        if (dist_from_A[npos] != static_cast<uint16_t>(kInvalidDist)) {
                            continue;
                        }
                        dist_from_A[npos] = d_next;
                        q.push(npos);
                    }
                }

                // Симметричный режим: только B≥A (верхний треугольник) — пара
                // {A,B} пишется потоком с меньшим индексом → без гонок, dist
                // симметрична (walls-only undirected). Directed: пишем ВСЮ строку
                // A (B=0..N-1) — block_dist_[A·N+B] = dist ИЗ A В B; строка A
                // принадлежит только этому потоку → тоже без гонок.
                const uint32_t B_begin = blockpdb_directed_ ? 0u : A;
                for (uint32_t B = B_begin; B < num_blocks_; B++) {
                    if (block_cells[B].empty()) {
                        continue;
                    }
                    uint16_t best = static_cast<uint16_t>(kInvalidDist);
                    for (uint32_t b_cell : block_cells[B]) {
                        const uint16_t d = dist_from_A[b_cell];
                        if (d < best) {
                            best = d;
                        }
                    }
                    if (blockpdb_directed_) {
                        block_dist_[static_cast<size_t>(A) * num_blocks_ + B] = best;
                    } else {
                        block_dist_[block_dist_index(A, B)] = best;
                    }
                }

                const uint32_t done =
                        nonempty_blocks_processed.fetch_add(1, std::memory_order_relaxed) + 1;
                if (done % 500 == 0) {
                    const double elapsed =
                            std::chrono::duration<double>(std::chrono::steady_clock::now() - build_start)
                                    .count();
                    DEBUG_LOG("[HM] BlockPDB: ", done, "/", num_blocks_,
                              " blocks done, elapsed ", elapsed, "s");
                }
            }
        });

        const double build_elapsed =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - build_start).count();
        DEBUG_LOG("[HM] BlockPDB: matrix ready, build wall=", build_elapsed,
                  "s");

        // Diagnostic: сравнить BlockPDB estimate с точным BFS на random pairs.
        // Лямбда block_pdb_dist внутри предполагает ГЕОМЕТРИЧЕСКИЕ блоки (row/col)
        // и симметричный block_dist_index → в cluster- и directed-режиме неверна,
        // пропускаем (get() и так корректен через cell_cluster_/block_dist_lookup).
        if (!cluster_mode_ && !blockpdb_directed_) {
            run_block_pdb_diagnostics(block_cells);
        }
        // Direction-aware diagnostic (iron, без Precomputed): покомпонентный
        // разрыв BlockPDB vs настоящий rotation-aware HM. Дорогой (200 node-BFS) →
        // только под LORR_HM_BLOCKPDB_VALIDATE=1, чтобы не грузить обычные прогоны.
        {
            const char *diag_env = std::getenv("LORR_HM_BLOCKPDB_VALIDATE");
            // diraware-BFS внутри предполагает единичные веса (forward/rotate=1);
            // на weighted GG (maze/room) он неверен → гейтим max_weight_==1.
            if (diag_env != nullptr && diag_env[0] == '1' && max_weight_ == 1) {
                run_blockpdb_diraware_diagnostics(block_cells);
            }
        }
    }
}

HeuristicMatrix::~HeuristicMatrix() {
    // Сначала гасим BG-билдеры (иначе free строк ниже гонялся бы с их
    // publish). Для прочих Kind пул пуст — no-op.
    stop_goal_rows_bg_pool();
    // Освобождаем owning-строки. Деструктор зовётся, когда g_hm пересоздаётся/умирает —
    // читателей уже нет. В рантайме строки never-free.
    for (auto &slot : astar_rows_) {  // TargetAStar
        delete slot.load(std::memory_order_relaxed);
    }
    for (auto &slot : agent_ball_rows_) {  // AgentBall persistent-поля (never-free в рантайме)
        delete slot.load(std::memory_order_relaxed);
    }
    for (auto &slot : goal_rows_) {  // GoalRows: активные строки
        delete[] slot.load(std::memory_order_relaxed);
    }
    for (const uint16_t *row : goal_rows_retired_) {  // GoalRows: retire прошлого sync
        delete[] row;
    }
    for (const uint16_t *row : goal_rows_worker_retired_) {  // GoalRows: вытеснено worker'ом,
        delete[] row;                                        // prepare ещё не забрал
    }
}

// ---------------------------------------------------------------------------
// HeuristicMatrix — target set management
// ---------------------------------------------------------------------------

void HeuristicMatrix::run_block_pdb_diagnostics(
        const std::vector<std::vector<uint32_t>> &block_cells) {
    const Map &map = get_map();
    const uint32_t rows = map.get_rows();
    const uint32_t cols = map.get_cols();

    std::vector<uint32_t> all_free;
    all_free.reserve(64 * 1024);
    for (uint32_t b = 0; b < num_blocks_; b++) {
        for (uint32_t pos : block_cells[b]) {
            all_free.push_back(pos);
        }
    }
    if (all_free.empty()) {
        DEBUG_LOG("[HM] BlockPDB diag: no free cells, skipping");
        return;
    }

    constexpr uint32_t kSamples = 200;
    std::mt19937 rng(0xB10CB101u);
    std::uniform_int_distribution<uint32_t> pick(
            0, static_cast<uint32_t>(all_free.size() - 1));

    std::vector<uint16_t> dist_scratch(matrix_size_,
                                        static_cast<uint16_t>(kInvalidDist));

    auto exact_bfs_dist = [&](uint32_t src, uint32_t tgt) -> uint32_t {
        std::fill(dist_scratch.begin(), dist_scratch.end(),
                  static_cast<uint16_t>(kInvalidDist));
        std::queue<uint32_t> q;
        dist_scratch[src] = 0;
        q.push(src);
        while (!q.empty()) {
            const uint32_t pos = q.front();
            q.pop();
            if (pos == tgt) {
                return dist_scratch[pos];
            }
            const uint32_t cur_d = dist_scratch[pos];
            if (cur_d + 1 >= kInvalidDist) {
                continue;
            }
            const uint16_t d_next = static_cast<uint16_t>(cur_d + 1);
            const int32_t r = static_cast<int32_t>((pos - 1) / cols);
            const int32_t c = static_cast<int32_t>((pos - 1) % cols);
            for (uint32_t dd = 0; dd < 4; dd++) {
                const int32_t nr = r + kDirRow[dd];
                const int32_t nc = c + kDirCol[dd];
                if (nr < 0 || nr >= static_cast<int32_t>(rows)) {
                    continue;
                }
                if (nc < 0 || nc >= static_cast<int32_t>(cols)) {
                    continue;
                }
                const uint32_t npos = static_cast<uint32_t>(nr) * cols
                                      + static_cast<uint32_t>(nc) + 1;
                if (!map.is_free(npos)) {
                    continue;
                }
                if (dist_scratch[npos] != static_cast<uint16_t>(kInvalidDist)) {
                    continue;
                }
                dist_scratch[npos] = d_next;
                q.push(npos);
            }
        }
        return kInvalidDist;
    };

    auto block_pdb_dist = [&](uint32_t src_pos, uint32_t tgt_pos) -> uint32_t {
        const int32_t r1 = static_cast<int32_t>((src_pos - 1) / cols);
        const int32_t c1 = static_cast<int32_t>((src_pos - 1) % cols);
        const int32_t r2 = static_cast<int32_t>((tgt_pos - 1) / cols);
        const int32_t c2 = static_cast<int32_t>((tgt_pos - 1) % cols);
        const uint32_t manhattan = static_cast<uint32_t>(
                (r1 < r2 ? r2 - r1 : r1 - r2) + (c1 < c2 ? c2 - c1 : c1 - c2));
        const uint32_t br1 = static_cast<uint32_t>(r1) / block_size_;
        const uint32_t bc1 = static_cast<uint32_t>(c1) / block_size_;
        const uint32_t br2 = static_cast<uint32_t>(r2) / block_size_;
        const uint32_t bc2 = static_cast<uint32_t>(c2) / block_size_;
        const uint32_t b_src = br1 * num_block_cols_ + bc1;
        const uint32_t b_tgt = br2 * num_block_cols_ + bc2;
        if (b_src == b_tgt) {
            return manhattan;
        }
        const uint16_t bd = block_dist_[block_dist_index(b_src, b_tgt)];
        if (bd == static_cast<uint16_t>(kInvalidDist)) {
            return manhattan;
        }
        return manhattan > static_cast<uint32_t>(bd) ? manhattan : static_cast<uint32_t>(bd);
    };

    uint64_t exact_sum = 0;
    uint64_t pdb_sum = 0;
    uint64_t manhattan_sum = 0;
    uint64_t valid_pairs = 0;
    uint64_t over_estimate_count = 0;
    int64_t worst_overestimate_diff = 0;
    int64_t worst_underestimate_diff = 0;
    uint64_t exact_total_ns = 0;
    uint64_t pdb_total_ns = 0;

    for (uint32_t s = 0; s < kSamples; s++) {
        const uint32_t src = all_free[pick(rng)];
        const uint32_t tgt = all_free[pick(rng)];
        if (src == tgt) {
            continue;
        }

        const auto t_e0 = std::chrono::steady_clock::now();
        const uint32_t d_exact = exact_bfs_dist(src, tgt);
        const auto t_e1 = std::chrono::steady_clock::now();
        if (d_exact == kInvalidDist) {
            continue;
        }

        const auto t_p0 = std::chrono::steady_clock::now();
        const uint32_t d_pdb = block_pdb_dist(src, tgt);
        const auto t_p1 = std::chrono::steady_clock::now();

        const int32_t r1 = static_cast<int32_t>((src - 1) / cols);
        const int32_t c1 = static_cast<int32_t>((src - 1) % cols);
        const int32_t r2 = static_cast<int32_t>((tgt - 1) / cols);
        const int32_t c2 = static_cast<int32_t>((tgt - 1) % cols);
        const uint32_t d_manhattan = static_cast<uint32_t>(
                (r1 < r2 ? r2 - r1 : r1 - r2) + (c1 < c2 ? c2 - c1 : c1 - c2));

        valid_pairs++;
        exact_sum += d_exact;
        pdb_sum += d_pdb;
        manhattan_sum += d_manhattan;
        const int64_t diff = static_cast<int64_t>(d_pdb) - static_cast<int64_t>(d_exact);
        if (diff > 0) {
            over_estimate_count++;
            if (diff > worst_overestimate_diff) {
                worst_overestimate_diff = diff;
            }
        } else if (diff < worst_underestimate_diff) {
            worst_underestimate_diff = diff;
        }

        exact_total_ns += static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(t_e1 - t_e0).count());
        pdb_total_ns += static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(t_p1 - t_p0).count());
    }

    if (valid_pairs == 0) {
        DEBUG_LOG("[HM] BlockPDB diag: no valid (reachable) pairs sampled");
        return;
    }

    const double mean_exact = static_cast<double>(exact_sum) / valid_pairs;
    const double mean_pdb = static_cast<double>(pdb_sum) / valid_pairs;
    const double mean_manhattan = static_cast<double>(manhattan_sum) / valid_pairs;
    const double ratio_pdb_to_exact = mean_pdb / mean_exact;
    const double ratio_manhattan_to_exact = mean_manhattan / mean_exact;
    const double exact_us = static_cast<double>(exact_total_ns) / 1000.0 / valid_pairs;
    const double pdb_ns = static_cast<double>(pdb_total_ns) / valid_pairs;

    DEBUG_LOG("[HM] BlockPDB diag (", valid_pairs, " reachable pairs, seed=0xB10CB101):");
    DEBUG_LOG("  mean exact BFS dist:    ", mean_exact);
    DEBUG_LOG("  mean BlockPDB dist:     ", mean_pdb,
              "  (ratio to exact: ", ratio_pdb_to_exact, ")");
    DEBUG_LOG("  mean manhattan dist:    ", mean_manhattan,
              "  (ratio to exact: ", ratio_manhattan_to_exact, ")");
    DEBUG_LOG("  pdb overestimates: ", over_estimate_count, "/", valid_pairs,
              " (max +", worst_overestimate_diff,
              ", max -", (-worst_underestimate_diff), ")");
    DEBUG_LOG("  per-query timing: exact BFS ", exact_us,
              " us, BlockPDB ", pdb_ns, " ns (",
              static_cast<uint64_t>(exact_us * 1000.0 / pdb_ns), "× faster)");
}

namespace {

// Аккумулятор покомпонентного разрыва BlockPDB vs точный HM. exact_cell —
// настоящий direction-aware cost-to-go (min по 4 ориентациям источника),
// grid_dist — walls-only 4-связный BFS (семантика самого BlockPDB), pdb —
// BlockPDB.get(). Инвариант теории: pdb ≤ grid ≤ exact. Нарушение pdb>grid
// или pdb>exact — настоящий БАГ (индексация / устаревшая матрица).
struct BlockPdbGapStats {
    uint64_t pairs = 0;
    uint64_t sum_exact = 0;
    uint64_t sum_grid = 0;
    uint64_t sum_pdb = 0;
    uint64_t sum_total_gap = 0;       // Σ (exact − pdb)
    uint64_t sum_aggregation_gap = 0; // Σ (grid − pdb)
    uint64_t sum_rotation_gap = 0;    // Σ (exact − grid)
    uint32_t max_total_gap = 0;
    uint32_t max_aggregation_gap = 0;
    uint32_t max_rotation_gap = 0;
    uint64_t pdb_exceeds_exact = 0;   // pdb > exact (БАГ)
    uint64_t pdb_exceeds_grid = 0;    // pdb > grid (БАГ)
    uint64_t severe_underestimate = 0; // pdb < 0.5·exact
    double sum_relative_error = 0.0;   // Σ (exact − pdb) / exact

    void add(uint32_t exact, uint32_t grid, uint32_t pdb) {
        pairs++;
        sum_exact += exact;
        sum_grid += grid;
        sum_pdb += pdb;
        const int64_t total_gap = static_cast<int64_t>(exact) - static_cast<int64_t>(pdb);
        const int64_t aggregation_gap = static_cast<int64_t>(grid) - static_cast<int64_t>(pdb);
        const int64_t rotation_gap = static_cast<int64_t>(exact) - static_cast<int64_t>(grid);
        if (total_gap < 0) {
            pdb_exceeds_exact++;
        } else {
            sum_total_gap += static_cast<uint64_t>(total_gap);
            if (static_cast<uint32_t>(total_gap) > max_total_gap) {
                max_total_gap = static_cast<uint32_t>(total_gap);
            }
        }
        if (aggregation_gap < 0) {
            pdb_exceeds_grid++;
        } else {
            sum_aggregation_gap += static_cast<uint64_t>(aggregation_gap);
            if (static_cast<uint32_t>(aggregation_gap) > max_aggregation_gap) {
                max_aggregation_gap = static_cast<uint32_t>(aggregation_gap);
            }
        }
        if (rotation_gap >= 0) {
            sum_rotation_gap += static_cast<uint64_t>(rotation_gap);
            if (static_cast<uint32_t>(rotation_gap) > max_rotation_gap) {
                max_rotation_gap = static_cast<uint32_t>(rotation_gap);
            }
        }
        if (exact > 0) {
            sum_relative_error += static_cast<double>(total_gap) / static_cast<double>(exact);
            if (static_cast<double>(pdb) < 0.5 * static_cast<double>(exact)) {
                severe_underestimate++;
            }
        }
    }

    void print(const char *label) const {
        if (pairs == 0) {
            DEBUG_LOG("[HM] BlockPDB validate ", label,
                      ": no reachable pairs sampled");
            return;
        }
        const double inv = 1.0 / static_cast<double>(pairs);
        DEBUG_LOG("[HM] BlockPDB validate ", label, " (", pairs, " pairs):\n",
                  "    mean exact(HM)=", static_cast<double>(sum_exact) * inv,
                  "  grid_BFS=", static_cast<double>(sum_grid) * inv,
                  "  pdb=", static_cast<double>(sum_pdb) * inv, "\n",
                  "    total_gap(exact-pdb):       mean=",
                  static_cast<double>(sum_total_gap) * inv,
                  "  max=", max_total_gap,
                  "  rel=", (sum_relative_error * inv * 100.0), "%\n",
                  "    aggregation_gap(grid-pdb):  mean=",
                  static_cast<double>(sum_aggregation_gap) * inv,
                  "  max=", max_aggregation_gap, "\n",
                  "    rotation_gap(exact-grid):   mean=",
                  static_cast<double>(sum_rotation_gap) * inv,
                  "  max=", max_rotation_gap, "\n",
                  "    severe underestimate (pdb<0.5*exact): ", severe_underestimate,
                  "/", pairs, "\n",
                  "    over-estimate pdb>exact=", pdb_exceeds_exact,
                  " (rot-aware докидывает повороты → pdb>grid=", pdb_exceeds_grid,
                  " ожидаемо; grid-режим: оба должны быть 0)");
    }
};

} // namespace

void HeuristicMatrix::validate_blockpdb_against_exact(const HeuristicMatrix &exact) const {
    ASSERT(kind_ == Kind::BlockPDB, 250, "validate: this is not BlockPDB");
    ASSERT(exact.kind_ == Kind::Precomputed, 251, "validate: exact is not Precomputed");

    // Геометрическая реконструкция block_cells ниже ((r/bs)*num_block_cols_+c/bs)
    // верна только для геом. блоков. В cluster-режиме num_block_cols_==0 →
    // bid=c/bs (колоночные полосы, не реальные кластеры из cell_cluster_) →
    // статистика бессмысленна, а bid может превысить num_blocks_ (OOB push_back
    // на разреженных широких картах). Пропускаем, как и run_block_pdb_diagnostics
    // (guard if(!cluster_mode_) выше). get() корректен через cell_cluster_.
    if (cluster_mode_) {
        DEBUG_LOG("[HM] BlockPDB validate: cluster mode — геом. реконструкция неверна, skip");
        return;
    }

    const Map &map = get_map();
    const uint32_t rows = map.get_rows();
    const uint32_t cols = map.get_cols();

    // Свободные клетки по блокам (block_cells конструктор не сохраняет — строим
    // заново той же формулой, что в Kind::BlockPDB ветке конструктора).
    std::vector<std::vector<uint32_t>> block_cells(num_blocks_);
    for (uint32_t pos = 1; pos < matrix_size_; pos++) {
        if (!map.is_free(pos)) {
            continue;
        }
        const uint32_t r = (pos - 1) / cols;
        const uint32_t c = (pos - 1) % cols;
        const uint32_t bid = (r / block_size_) * num_block_cols_ + (c / block_size_);
        block_cells[bid].push_back(pos);
    }

    // Single-source walls-only 4-связный BFS — заполняет dist_scratch от src_cell.
    // Та же семантика, что block_dist_ build (kDirRow/kDirCol, map.is_free).
    std::vector<uint16_t> dist_scratch(matrix_size_, static_cast<uint16_t>(kInvalidDist));
    std::vector<uint32_t> touched;
    auto grid_bfs_from = [&](uint32_t src_cell) {
        for (uint32_t pos : touched) {
            dist_scratch[pos] = static_cast<uint16_t>(kInvalidDist);
        }
        touched.clear();
        std::queue<uint32_t> q;
        dist_scratch[src_cell] = 0;
        touched.push_back(src_cell);
        q.push(src_cell);
        while (!q.empty()) {
            const uint32_t pos = q.front();
            q.pop();
            const uint32_t cur_d = dist_scratch[pos];
            if (cur_d + 1 >= kInvalidDist) {
                continue;
            }
            const uint16_t d_next = static_cast<uint16_t>(cur_d + 1);
            const int32_t r = static_cast<int32_t>((pos - 1) / cols);
            const int32_t c = static_cast<int32_t>((pos - 1) % cols);
            for (uint32_t d = 0; d < 4; d++) {
                const int32_t nr = r + kDirRow[d];
                const int32_t nc = c + kDirCol[d];
                if (nr < 0 || nr >= static_cast<int32_t>(rows)) {
                    continue;
                }
                if (nc < 0 || nc >= static_cast<int32_t>(cols)) {
                    continue;
                }
                const uint32_t npos = static_cast<uint32_t>(nr) * cols
                                      + static_cast<uint32_t>(nc) + 1;
                if (!map.is_free(npos)) {
                    continue;
                }
                if (dist_scratch[npos] != static_cast<uint16_t>(kInvalidDist)) {
                    continue;
                }
                dist_scratch[npos] = d_next;
                touched.push_back(npos);
                q.push(npos);
            }
        }
    };

    // Per-orientation сравнение — ровно как планировщик дёргает get(path.back(),
    // target) с КОНКРЕТНОЙ ориентацией. Для каждой ориентации источника a:
    // exact HM (exact.get(node,b)) vs BlockPDB get(node,b). grid g (walls-only
    // ходы, ориентации-независим) — общий, для декомпозиции rotation/aggregation.
    // min-по-ориентациям СКРЫЛ бы стартовый разворот — поэтому НЕ минимизируем.
    auto add_per_orientation = [&](BlockPdbGapStats &stats, uint32_t a, uint32_t b,
                                   uint32_t g) {
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            const uint32_t node = graph_->get_node(a, dir);
            if (node == 0) {
                continue;
            }
            const uint32_t e = exact.get(node, b);
            const uint32_t p = get(node, b);
            if (e == kInvalidDist || p == kInvalidDist) {
                continue;
            }
            stats.add(e, g, p);
        }
    };

    std::vector<uint32_t> nonempty_blocks;
    for (uint32_t b = 0; b < num_blocks_; b++) {
        if (block_cells[b].size() >= 2) {
            nonempty_blocks.push_back(b);
        }
    }
    if (nonempty_blocks.size() < 2) {
        DEBUG_LOG("[HM] BlockPDB validate: <2 non-trivial blocks, skipping");
        return;
    }

    std::mt19937 rng(0xB10CD1A6u);
    std::shuffle(nonempty_blocks.begin(), nonempty_blocks.end(), rng);

    DEBUG_LOG("[HM] BlockPDB validate START: block_size=", block_size_,
              ", grid=", num_block_rows_, "×", num_block_cols_,
              " (", num_blocks_, " blocks, ", nonempty_blocks.size(),
              " with >=2 free cells)");

    // ── Тест A: внутри одного блока (все упорядоченные пары) ─────────────────
    constexpr uint32_t kWithinBlocks = 12;
    BlockPdbGapStats within;
    const uint32_t within_count = std::min<uint32_t>(kWithinBlocks,
            static_cast<uint32_t>(nonempty_blocks.size()));
    for (uint32_t i = 0; i < within_count; i++) {
        const std::vector<uint32_t> &cells = block_cells[nonempty_blocks[i]];
        for (uint32_t a : cells) {
            grid_bfs_from(a);
            for (uint32_t b : cells) {
                if (a == b) {
                    continue;
                }
                const uint32_t g = dist_scratch[b];
                if (g == static_cast<uint16_t>(kInvalidDist)) {
                    continue;
                }
                add_per_orientation(within, a, b, g);
            }
        }
    }
    within.print("A within-block");

    // ── Тест B: между двумя случайными блоками (все кросс-пары) ──────────────
    constexpr uint32_t kBetweenPairs = 24;
    BlockPdbGapStats between;
    uint32_t sampled_pairs = 0;
    for (uint32_t i = 0; i + 1 < nonempty_blocks.size() && sampled_pairs < kBetweenPairs; i += 2) {
        const uint32_t block_a = nonempty_blocks[i];
        const uint32_t block_b = nonempty_blocks[i + 1];
        const std::vector<uint32_t> &cells_a = block_cells[block_a];
        const std::vector<uint32_t> &cells_b = block_cells[block_b];
        uint64_t pairs_before = between.pairs;
        for (uint32_t a : cells_a) {
            grid_bfs_from(a);
            for (uint32_t b : cells_b) {
                const uint32_t g = dist_scratch[b];
                if (g == static_cast<uint16_t>(kInvalidDist)) {
                    continue;  // cross-component пара — пропускаем
                }
                add_per_orientation(between, a, b, g);
            }
        }
        if (between.pairs > pairs_before) {
            sampled_pairs++;
        }
    }
    between.print("B between-blocks");

    DEBUG_LOG("[HM] BlockPDB validate DONE");
}

void HeuristicMatrix::run_blockpdb_diraware_diagnostics(
        const std::vector<std::vector<uint32_t>> &block_cells) {
    const Map &map = get_map();
    const uint32_t rows = map.get_rows();
    const uint32_t cols = map.get_cols();

    std::vector<uint32_t> all_free;
    all_free.reserve(64 * 1024);
    for (uint32_t b = 0; b < num_blocks_; b++) {
        for (uint32_t pos : block_cells[b]) {
            all_free.push_back(pos);
        }
    }
    if (all_free.empty()) {
        DEBUG_LOG("[HM] BlockPDB diraware diag: no free cells, skipping");
        return;
    }

    // Grid (walls-only) BFS — early-out на tgt, touched-reset (без полного fill).
    std::vector<uint16_t> grid_scratch(matrix_size_, static_cast<uint16_t>(kInvalidDist));
    std::vector<uint32_t> grid_touched;
    auto grid_bfs_dist = [&](uint32_t src, uint32_t tgt) -> uint32_t {
        for (uint32_t pos : grid_touched) {
            grid_scratch[pos] = static_cast<uint16_t>(kInvalidDist);
        }
        grid_touched.clear();
        std::queue<uint32_t> q;
        grid_scratch[src] = 0;
        grid_touched.push_back(src);
        q.push(src);
        while (!q.empty()) {
            const uint32_t pos = q.front();
            q.pop();
            if (pos == tgt) {
                return grid_scratch[pos];
            }
            const uint32_t cur_d = grid_scratch[pos];
            if (cur_d + 1 >= kInvalidDist) {
                continue;
            }
            const uint16_t d_next = static_cast<uint16_t>(cur_d + 1);
            const int32_t r = static_cast<int32_t>((pos - 1) / cols);
            const int32_t c = static_cast<int32_t>((pos - 1) % cols);
            for (uint32_t dd = 0; dd < 4; dd++) {
                const int32_t nr = r + kDirRow[dd];
                const int32_t nc = c + kDirCol[dd];
                if (nr < 0 || nr >= static_cast<int32_t>(rows)) {
                    continue;
                }
                if (nc < 0 || nc >= static_cast<int32_t>(cols)) {
                    continue;
                }
                const uint32_t npos = static_cast<uint32_t>(nr) * cols
                                      + static_cast<uint32_t>(nc) + 1;
                if (!map.is_free(npos)) {
                    continue;
                }
                if (grid_scratch[npos] != static_cast<uint16_t>(kInvalidDist)) {
                    continue;
                }
                grid_scratch[npos] = d_next;
                grid_touched.push_back(npos);
                q.push(npos);
            }
        }
        return kInvalidDist;
    };

    // Direction-aware (rotation-aware) BFS по графу узлов (cell,dir): forward +
    // поворот = 1. Настоящий HM-cost, который видит планировщик. early-out: BFS
    // dist-ordered → первая достигнутая ориентация tgt-клетки даёт min.
    std::vector<uint16_t> dir_scratch(stride_, static_cast<uint16_t>(kInvalidDist));
    std::vector<uint32_t> dir_touched;
    auto diraware_bfs_dist = [&](uint32_t src_node, uint32_t tgt_cell) -> uint32_t {
        for (uint32_t node : dir_touched) {
            dir_scratch[node] = static_cast<uint16_t>(kInvalidDist);
        }
        dir_touched.clear();
        std::queue<uint32_t> q;
        dir_scratch[src_node] = 0;
        dir_touched.push_back(src_node);
        q.push(src_node);
        while (!q.empty()) {
            const uint32_t node = q.front();
            q.pop();
            const uint32_t cur_d = dir_scratch[node];
            if (graph_->get_pos(node).get_pos() == tgt_cell) {
                return cur_d;
            }
            if (cur_d + 1 >= kInvalidDist) {
                continue;
            }
            const uint16_t d_next = static_cast<uint16_t>(cur_d + 1);
            for (uint32_t action = 0; action < 3; action++) {
                const uint32_t to = graph_->get_to_node(node, action);
                if (to == 0) {
                    continue;
                }
                if (dir_scratch[to] != static_cast<uint16_t>(kInvalidDist)) {
                    continue;
                }
                dir_scratch[to] = d_next;
                dir_touched.push_back(to);
                q.push(to);
            }
        }
        return kInvalidDist;
    };

    constexpr uint32_t kSamples = 200;
    std::mt19937 rng(0xD15A1B1Eu);
    std::uniform_int_distribution<uint32_t> pick(
            0, static_cast<uint32_t>(all_free.size() - 1));
    std::uniform_int_distribution<uint32_t> pick_dir(0, DIRECTIONS_NUM - 1);

    BlockPdbGapStats stats;
    for (uint32_t s = 0; s < kSamples; s++) {
        const uint32_t src = all_free[pick(rng)];
        const uint32_t tgt = all_free[pick(rng)];
        if (src == tgt) {
            continue;
        }
        uint32_t src_node = 0;
        const uint32_t start_dir = pick_dir(rng);
        for (uint32_t k = 0; k < DIRECTIONS_NUM; k++) {
            const uint32_t dir = (start_dir + k) % DIRECTIONS_NUM;
            src_node = graph_->get_node(src, dir);
            if (src_node != 0) {
                break;
            }
        }
        if (src_node == 0) {
            continue;
        }
        const uint32_t e = diraware_bfs_dist(src_node, tgt);
        if (e == kInvalidDist) {
            continue;
        }
        const uint32_t g = grid_bfs_dist(src, tgt);
        if (g == static_cast<uint16_t>(kInvalidDist)) {
            continue;
        }
        const uint32_t p = get(src_node, tgt);
        if (p == kInvalidDist) {
            continue;
        }
        stats.add(e, g, p);
    }
    stats.print(block_rotation_aware_
                        ? "DIRAWARE iron (rot-aware get)"
                        : "DIRAWARE iron (grid get)");
}

void HeuristicMatrix::add_target(uint32_t target_pos) {
    if (kind_ != Kind::Lazy) {
        return;
    }
    ASSERT(graph_, 120, "graph not set");
    ASSERT(target_pos && target_pos < matrix_size_, 121, "invalid target");
    const uint32_t row = pos_to_row_[target_pos];
    ASSERT(row != 0, 189, "Lazy.add_target: target_pos is not a free cell");
    if (matrix_[row].empty()) {
        matrix_[row].resize(stride_);
        build_row(target_pos, *graph_, max_weight_, matrix_[row].data());
        built_targets_.push_back(target_pos);
    }
}

void HeuristicMatrix::remove_target(uint32_t target_pos) {
    if (kind_ != Kind::Lazy) {
        return;
    }
    ASSERT(target_pos && target_pos < matrix_size_, 122, "invalid target");
    const uint32_t row = pos_to_row_[target_pos];
    ASSERT(row != 0, 190, "Lazy.remove_target: target_pos is not a free cell");
    if (matrix_[row].empty()) {
        return;
    }
    std::vector<uint16_t>().swap(matrix_[row]);
    auto it = std::find(built_targets_.begin(), built_targets_.end(), target_pos);
    if (it != built_targets_.end()) {
        // Order doesn't matter — pop-and-swap is O(1).
        *it = built_targets_.back();
        built_targets_.pop_back();
    }
}

void HeuristicMatrix::sync_targets(const std::vector<uint32_t> &active,
                                   TimePoint deadline) {
    if (kind_ != Kind::Lazy) {
        return;
    }
    ASSERT(graph_, 123, "graph not set");

    // Desired set of target ids (stored as map cell pos), фильтр —
    // только реально валидные клетки. Reuse the scratch hashtable across
    // ticks to avoid malloc churn on large active sets.
    desired_scratch_.clear();
    desired_scratch_.reserve(active.size() * 2);
    for (uint32_t t : active) {
        if (t && t < matrix_size_ && pos_to_row_[t] != 0) {
            desired_scratch_.insert(t);
        }
    }

    // Evict rows that are currently built but no longer wanted.
    // Also drop from `desired_scratch_` any target whose row is already
    // built — those need no work.
    std::vector<uint32_t> to_build;
    to_build.reserve(desired_scratch_.size());

    // Walk the currently-tracked built set. Using matrix iteration on huge
    // maps would be wasteful; track built ids explicitly.
    std::vector<uint32_t> keep;
    keep.reserve(built_targets_.size());
    for (uint32_t t : built_targets_) {
        auto it = desired_scratch_.find(t);
        if (it == desired_scratch_.end()) {
            // No longer needed — evict.
            std::vector<uint16_t>().swap(matrix_[pos_to_row_[t]]);
        } else {
            keep.push_back(t);
            desired_scratch_.erase(it);
        }
    }

    // Everything left in `desired_scratch_` is a new target that must be
    // built.
    to_build.assign(desired_scratch_.begin(), desired_scratch_.end());
    desired_scratch_.clear();

    // Parallel Dijkstra expansions for the new targets. Deadline — общий для
    // всех потоков; каждый перед следующей итерацией проверяет get_now() < deadline
    // и выходит, если вышли за срок. Оставшиеся targets остаются empty
    // и попадут в manhattan-fallback (manhattan × max_weight_) при get().
    if (!to_build.empty()) {
        launch_threads(get_config().threads, [&](uint32_t thr) {
            for (size_t i = thr; i < to_build.size(); i += get_config().threads) {
                if (get_now() >= deadline) {
                    return;
                }
                const uint32_t t = to_build[i];
                const uint32_t row = pos_to_row_[t];
                matrix_[row].resize(stride_);
                build_row(t, *graph_, max_weight_, matrix_[row].data());
            }
        });
    }

    // Кладём в built_targets_ только фактически построенные rows.
    // Те, чьё построение отменил deadline, остаются empty — их get() вернёт
    // manhattan-оценку (manhattan × max_weight_), при следующем sync_targets()
    // они заново попадут в to_build.
    for (uint32_t t : to_build) {
        if (!matrix_[pos_to_row_[t]].empty()) {
            keep.push_back(t);
        }
    }
    built_targets_ = std::move(keep);
}

namespace {

// Канарейка GoalRows-строки: kGoalRowsCanaryWords сторожевых uint16 сразу за
// полезной частью буфера (аллокация на них больше). Пишутся при build,
// проверяются на evict/free и полным сканом живых строк каждый sync — порча
// (запись мимо конца строки) ловится в пределах одного boundary от
// возникновения с именем цели, а не отложенным крашем std::list в Simulator
// (класс §0a/§0b). Проверки под LORR_ENABLE_ASSERT (в submission выключены).
constexpr uint32_t kGoalRowsCanaryWords = 8;
constexpr uint16_t kGoalRowsCanaryPattern = 0xBEEF;

void write_goal_row_canary(uint16_t *row_begin, uint32_t payload_len) {
    for (uint32_t i = 0; i < kGoalRowsCanaryWords; i++) {
        row_begin[payload_len + i] = kGoalRowsCanaryPattern;
    }
}

#ifdef LORR_ENABLE_ASSERT
bool goal_row_canary_intact(const uint16_t *row_begin, uint32_t payload_len) {
    for (uint32_t i = 0; i < kGoalRowsCanaryWords; i++) {
        if (row_begin[payload_len + i] != kGoalRowsCanaryPattern) {
            return false;
        }
    }
    return true;
}
#endif

} // namespace

void HeuristicMatrix::sync_goal_rows_prepare(
        const std::vector<std::pair<uint32_t, uint32_t>> &agent_target_pairs) {
    if (kind_ != Kind::GoalRows) {
        return;
    }
    ASSERT(graph_, 233, "goal_rows: graph not set");
    const uint32_t payload_len = goal_rows_payload_len();

    // BG-режим: pending/built/retired-списки конкурентно трогают билдеры —
    // вся мутационная часть prepare идёт под их мьютексом (unique_lock
    // отпускается на любом выходе). Билдер, заблокированный здесь на
    // добавлении в built_, уже опубликовал строку atomic-exchange'ем — evict
    // ниже его слот не тронет (цель ещё не в built_), консистентность
    // разрешится следующим prepare.
    std::unique_lock<std::mutex> bg_lock;
    if (goal_rows_bg_builder_) {
        bg_lock = std::unique_lock<std::mutex>(goal_rows_bg_mutex_);
    }

#ifdef LORR_ENABLE_ASSERT
    // Канарейка-скан живых строк: амортизирован (каждый 16-й prepare) — полный
    // проход по 10k строк на boundary-тике main'а стоит ~8 мс кэш-миссов, а
    // boundary-тик и так на грани move_time_limit (dead-тики).
    if (goal_rows_prepare_counter_ % 16u == 0u) {
        for (const uint32_t built_target : goal_rows_built_) {
            const uint16_t *live_row =
                    goal_rows_[pos_to_row_[built_target]].load(std::memory_order_acquire);
            if (live_row != nullptr && !goal_row_canary_intact(live_row, payload_len)) {
                ASSERT(false, 234,
                       "goal_rows: canary smashed (live row, target="
                               + std::to_string(built_target) + ")");
            }
        }
    }
#endif
    goal_rows_prepare_counter_++;

    // Отложенный free прошлого цикла: с момента retire прошёл полный solve-цикл
    // (prepare зовётся при idle worker), отставших читателей вытесненных строк нет.
    for (const uint16_t *row : goal_rows_retired_) {
#ifdef LORR_ENABLE_ASSERT
        if (!goal_row_canary_intact(row, payload_len)) {
            ASSERT(false, 235, "goal_rows: canary smashed (retired row)");
        }
#endif
        delete[] row;
    }
    goal_rows_retired_.clear();
    // Строки, вытесненные refresh-exchange'ем на worker'е за прошлое solve-окно,
    // переходят в retired и будут освобождены следующим prepare (полный цикл).
    goal_rows_retired_ = std::move(goal_rows_worker_retired_);
    goal_rows_worker_retired_.clear();

    // Mode-robustness: пустой agent_target_pairs = «в этом вызове нет данных о
    // целях», НЕ «активных целей не осталось». В SYNC_STEP/LEAD_STEP/DEFAULT за
    // тик бывает НЕСКОЛЬКО sync-call-site: executor_dispatch синкает HM ДО
    // подмены task data из bridge-кэша (env->curr_task_schedule ещё пустой), а
    // валидный вызов приходит из priority_tpg ПОСЛЕ подмены. Если evict'ить по
    // пустому набору — пустой вызов чередуется с валидным и сбрасывает все
    // строки (rows→0 каждый тик → вечный Manhattan-fallback → −93% throughput
    // на orz). НЕ трогаем built/pending при пустом наборе (retired-free выше уже
    // отработал — утечки нет). В STEP launch зовёт с непустым snapshot → no-op.
    if (agent_target_pairs.empty()) {
        return;
    }

    // Желаемый набор целей (дедуп; agent-часть пары не нужна — строка глобальная).
    desired_scratch_.clear();
    desired_scratch_.reserve(agent_target_pairs.size() * 2);
    for (const auto &pair : agent_target_pairs) {
        const uint32_t target_pos = pair.second;
        if (target_pos != 0 && target_pos < matrix_size_ && pos_to_row_[target_pos] != 0) {
            desired_scratch_.insert(target_pos);
        }
    }

    // Evict строк неактивных целей (в retire, не free) + отсев уже построенных.
    std::vector<uint32_t> keep;
    keep.reserve(goal_rows_built_.size());
    uint32_t evicted_count = 0;
    for (const uint32_t target_pos : goal_rows_built_) {
        const auto it = desired_scratch_.find(target_pos);
        if (it == desired_scratch_.end()) {
            const uint16_t *row = goal_rows_[pos_to_row_[target_pos]].exchange(
                    nullptr, std::memory_order_acq_rel);
            if (row != nullptr) {
                goal_rows_retired_.push_back(row);
            }
            evicted_count++;
        } else {
            keep.push_back(target_pos);
            desired_scratch_.erase(it);
        }
    }

    goal_rows_pending_build_.assign(desired_scratch_.begin(), desired_scratch_.end());
    desired_scratch_.clear();
    uint32_t dropped_by_cap = 0;
    if (keep.size() + goal_rows_pending_build_.size() > goal_rows_max_) {
        const size_t build_budget =
                goal_rows_max_ > keep.size() ? goal_rows_max_ - keep.size() : 0;
        dropped_by_cap = static_cast<uint32_t>(
                goal_rows_pending_build_.size() - build_budget);
        goal_rows_pending_build_.resize(build_budget);
    }
    goal_rows_built_ = std::move(keep);
    goal_rows_pending_new_count_ =
            static_cast<uint32_t>(goal_rows_pending_build_.size());

    // GoalRows-DHM refresh: круговым курсором добавить batch УЖЕ построенных
    // целей на пересборку со свежим penalty (worker выполнит после новых целей;
    // не успевшее к deadline просто останется со старой строкой до своего
    // следующего захода курсора).
    if (goal_rows_dhm_lambda_ > 0.0 && goal_rows_refresh_batch_ > 0
        && !goal_rows_built_.empty()) {
        const uint32_t batch = std::min<uint32_t>(
                goal_rows_refresh_batch_,
                static_cast<uint32_t>(goal_rows_built_.size()));
        for (uint32_t i = 0; i < batch; i++) {
            if (goal_rows_refresh_cursor_ >= goal_rows_built_.size()) {
                goal_rows_refresh_cursor_ = 0;
            }
            goal_rows_pending_build_.push_back(
                    goal_rows_built_[goal_rows_refresh_cursor_++]);
        }
    }

    if (evicted_count != 0 || dropped_by_cap != 0 || !goal_rows_pending_build_.empty()) {
        DEBUG_LOG("[HM] GoalRows prepare: pending ", goal_rows_pending_build_.size(),
                  " (evicted ", evicted_count, ", cap-drop ", dropped_by_cap,
                  "), rows ", goal_rows_built_.size(), " ≈ ",
                  (static_cast<uint64_t>(goal_rows_built_.size()) * payload_len * 2) >> 20,
                  " MiB");
    }
    if (goal_rows_bg_builder_ && !goal_rows_pending_build_.empty()) {
        bg_lock.unlock();
        goal_rows_bg_cv_.notify_all();
    }
}

void HeuristicMatrix::build_pending_goal_rows(TimePoint deadline) {
    if (kind_ != Kind::GoalRows || goal_rows_bg_builder_
        || goal_rows_pending_build_.empty()) {
        // BG-режим: pending разбирают фоновые билдеры, solve-окно worker'а
        // на стройку не тратится.
        return;
    }
    const TimePoint build_start = get_now();
    const uint32_t payload_len = goal_rows_payload_len();
    const std::vector<uint32_t> to_build = std::move(goal_rows_pending_build_);
    goal_rows_pending_build_.clear();
    const uint32_t new_count = goal_rows_pending_new_count_;
    goal_rows_pending_new_count_ = 0;

    // GoalRows-DHM: per-cell penalty из published-снапшота heatmap'а — один раз
    // на весь build-батч (publish идёт в launch при idle worker → снапшот
    // заморожен на всё solve-окно, читаем без гонок, как cell-DHM).
    // GoalRows-GG (статическая направленная разметка) приоритетнее DHM (congestion):
    // при обоих включённых веса рёбер из GG побеждают, congestion-penalty не строим.
    const bool gg_weighted = goal_rows_gg_cost_active_;
    const bool weighted = !gg_weighted && goal_rows_dhm_lambda_ > 0.0;
    std::vector<uint16_t> penalty_by_cell;
    uint32_t max_penalty = 0;
    if (weighted) {
        const MovementHeatmap &heatmap = get_movement_heatmap();
        const float field_max = heatmap.read_max();
        if (field_max > 0.0f) {
            penalty_by_cell.assign(matrix_size_, 0u);
            const double inv_max = 1.0 / static_cast<double>(field_max);
            for (uint32_t pos = 1; pos < matrix_size_; pos++) {
                if (pos_to_row_[pos] == 0) {
                    continue;
                }
                const double normalized =
                        static_cast<double>(heatmap.get(pos)) * inv_max;
                const uint32_t penalty = static_cast<uint32_t>(std::lround(
                        goal_rows_dhm_lambda_ * normalized * goal_rows_dhm_scale_));
                penalty_by_cell[pos] = static_cast<uint16_t>(
                        std::min<uint32_t>(penalty, 4096u));
                max_penalty = std::max<uint32_t>(max_penalty, penalty_by_cell[pos]);
            }
        }
    }
    const bool weighted_active = weighted && max_penalty > 0;

    std::vector<uint8_t> built_flags(to_build.size(), 0u);
    std::atomic<uint32_t> next_index{0};
    std::mutex worker_retired_mutex;
    launch_threads(get_config().threads, [&](uint32_t /*thr*/) {
        GoalRowBuildScratch scratch;
        while (true) {
            const uint32_t i = next_index.fetch_add(1, std::memory_order_relaxed);
            if (i >= to_build.size()) {
                break;
            }
            if (get_now() >= deadline) {
                break;  // не успевшие цели вернутся в pending следующим prepare
            }
            const uint32_t target_pos = to_build[i];
            const uint16_t *row = build_goal_row_payload(
                    target_pos, scratch,
                    weighted_active ? &penalty_by_cell : nullptr, max_penalty);
            // exchange (не store): refresh-пересборка вытесняет старую строку —
            // её указатель уходит в worker_retired (free через prepare-цикл).
            const uint16_t *previous_row = goal_rows_[pos_to_row_[target_pos]].exchange(
                    row, std::memory_order_acq_rel);
            if (previous_row != nullptr) {
                const std::lock_guard<std::mutex> lk(worker_retired_mutex);
                goal_rows_worker_retired_.push_back(previous_row);
            }
            built_flags[i] = 1u;
        }
    });
    uint32_t built_count = 0;
    uint32_t refreshed_count = 0;
    for (size_t i = 0; i < to_build.size(); i++) {
        if (built_flags[i] == 0u) {
            continue;
        }
        if (i < new_count) {
            goal_rows_built_.push_back(to_build[i]);
            built_count++;
        } else {
            refreshed_count++;
        }
    }

    if (built_count != 0 || refreshed_count != 0 || built_count != new_count) {
        const auto build_ms = std::chrono::duration_cast<Milliseconds>(
                get_now() - build_start).count();
        DEBUG_LOG("[HM] GoalRows build: new ", built_count, "/", new_count,
                  ", refreshed ", refreshed_count, "/", to_build.size() - new_count,
                  (gg_weighted ? " (GG edge_max "
                               : weighted_active ? " (DHM max_penalty " : " (penalty off "),
                  (gg_weighted ? goal_rows_edge_max_cost_ : max_penalty),
                  "), rows ", goal_rows_built_.size(), " ≈ ",
                  (static_cast<uint64_t>(goal_rows_built_.size()) * payload_len * 2) >> 20,
                  " MiB, ", build_ms, " ms");
    }
}

void HeuristicMatrix::sync_goal_rows(
        const std::vector<std::pair<uint32_t, uint32_t>> &agent_target_pairs,
        TimePoint deadline) {
    if (kind_ != Kind::GoalRows) {
        return;
    }
    // Не-STEP путь (bridge, planner-контекст, конкурентного worker'а нет):
    // prepare + build одним заходом, build ограничен goal_rows_build_ms.
    const TimePoint sync_start = get_now();
    sync_goal_rows_prepare(agent_target_pairs);
    const TimePoint build_deadline = goal_rows_build_ms_ > 0
            ? std::min(deadline, sync_start + Milliseconds(goal_rows_build_ms_))
            : deadline;
    build_pending_goal_rows(build_deadline);
}

#ifdef LORR_ENABLE_ASSERT
void HeuristicMatrix::verify_goal_row_half(const uint16_t *row,
                                           const std::vector<uint16_t> &full_dists,
                                           uint32_t target_pos) const {
    constexpr uint32_t kSampleStride = 997;
    uint32_t seen_odd_free = 0;
    for (uint32_t pos = 1; pos < matrix_size_; pos++) {
        if (pos_to_row_[pos] == 0 || pos_to_half_row_[pos] != 0 || pos == target_pos) {
            continue;
        }
        seen_odd_free++;
        if (seen_odd_free % kSampleStride != 0u) {
            continue;
        }
        const uint32_t reconstructed = goal_rows_half_neighbor_min(row, pos);
        const uint32_t exact = static_cast<uint32_t>(full_dists[pos_to_row_[pos]]);
        // Сатурированный хвост weighted-build (kInvalidDist−1) допускает
        // расхождение восстановления в пределах насыщения — обе стороны
        // означают «очень далеко».
        const bool saturated = exact >= kInvalidDist - 1u
                && reconstructed >= kInvalidDist - 1u;
        ASSERT(reconstructed == exact || saturated, 236,
               "goal_rows half: Bellman mismatch pos=" + std::to_string(pos)
                       + " reconstructed=" + std::to_string(reconstructed)
                       + " exact=" + std::to_string(exact)
                       + " target=" + std::to_string(target_pos));
    }
}
#endif  // LORR_ENABLE_ASSERT

const uint16_t *HeuristicMatrix::build_goal_row_payload(
        uint32_t target_pos,
        GoalRowBuildScratch &scratch,
        const std::vector<uint16_t> *penalty_by_cell,
        uint32_t max_penalty) {
    const uint32_t payload_len = goal_rows_payload_len();
    std::unique_ptr<uint16_t[]> row(new uint16_t[payload_len + kGoalRowsCanaryWords]);
    uint16_t *build_dists = row.get();
    if (goal_rows_half_) {
        // Half-решётка: build заполняет ПОЛНОЕ поле (BFS/Дейкстре нужны все
        // клетки для релаксации) в переиспользуемый скретч потока, в строку
        // уходит компакт-копия чётных клеток по goal_rows_half_source_row_.
        scratch.full.resize(free_cells_count_ + 1);
        build_dists = scratch.full.data();
    }
    if (goal_rows_directed_) {
        // per-node строка: точная направленная взвешенная дистанция
        // до цели (повороты + GG-веса), как Precomputed. get() индексирует
        // её напрямую source_node. Уважает GG one-way (backward Dijkstra).
        build_row(target_pos, *graph_, max_weight_, build_dists);
    } else if (goal_rows_gg_cost_active_) {
        build_goal_row_gg_weighted(target_pos, build_dists, scratch.dist,
                                   scratch.buckets);
    } else if (penalty_by_cell != nullptr && max_penalty > 0) {
        build_goal_row_weighted(target_pos, build_dists, *penalty_by_cell,
                                max_penalty, scratch.dist, scratch.buckets);
    } else {
        build_goal_row(target_pos, build_dists, scratch.queue);
    }
    if (goal_rows_half_) {
        row[0] = static_cast<uint16_t>(kInvalidDist);
        for (uint32_t half = 1; half <= goal_rows_half_count_; half++) {
            row[half] = scratch.full[goal_rows_half_source_row_[half]];
        }
#ifdef LORR_ENABLE_ASSERT
        verify_goal_row_half(row.get(), scratch.full, target_pos);
#endif
    }
    write_goal_row_canary(row.get(), payload_len);
    return row.release();
}

void HeuristicMatrix::goal_rows_bg_worker_loop() {
    GoalRowBuildScratch scratch;
    while (true) {
        uint32_t target_pos = 0;
        {
            std::unique_lock<std::mutex> lock(goal_rows_bg_mutex_);
            goal_rows_bg_cv_.wait(lock, [this] {
                return goal_rows_bg_stop_ || !goal_rows_pending_build_.empty();
            });
            if (goal_rows_bg_stop_) {
                return;
            }
            target_pos = goal_rows_pending_build_.back();
            goal_rows_pending_build_.pop_back();
        }
        // Дубликат в очереди (цель уже опубликована другим билдером /
        // пере-добавлена prepare'ом до попадания в built) — пропуск по
        // non-null слоту: refresh-пересборок в BG-режиме нет (DHM гейтнут).
        if (goal_rows_[pos_to_row_[target_pos]].load(std::memory_order_acquire)
            != nullptr) {
            continue;
        }
        const uint16_t *row =
                build_goal_row_payload(target_pos, scratch, nullptr, 0);
        const uint16_t *previous_row = goal_rows_[pos_to_row_[target_pos]].exchange(
                row, std::memory_order_acq_rel);
        {
            const std::lock_guard<std::mutex> lock(goal_rows_bg_mutex_);
            if (previous_row != nullptr) {
                goal_rows_worker_retired_.push_back(previous_row);
            }
            // Дедуп built_: два билдера могли построить один target
            // (дубликат пере-добавлен prepare'ом в окне стройки). Дубль в
            // built_ ломал бы evict (второе вхождение вытесняет ЖИВУЮ строку,
            // цель навсегда числится построенной) — вставляем однократно.
            if (std::find(goal_rows_built_.begin(), goal_rows_built_.end(),
                          target_pos) == goal_rows_built_.end()) {
                goal_rows_built_.push_back(target_pos);
            }
        }
    }
}

void HeuristicMatrix::stop_goal_rows_bg_pool() {
    if (goal_rows_bg_pool_.empty()) {
        return;
    }
    {
        const std::lock_guard<std::mutex> lock(goal_rows_bg_mutex_);
        goal_rows_bg_stop_ = true;
    }
    goal_rows_bg_cv_.notify_all();
    for (std::thread &builder : goal_rows_bg_pool_) {
        builder.join();
    }
    goal_rows_bg_pool_.clear();
}

void HeuristicMatrix::build_goal_row(uint32_t target_pos,
                                     uint16_t *dists,
                                     std::vector<uint32_t> &queue_scratch) const {
    constexpr uint16_t kUnreached = static_cast<uint16_t>(kInvalidDist);
    std::fill_n(dists, free_cells_count_ + 1, kUnreached);
    const int32_t cols = static_cast<int32_t>(get_map().get_cols());
    // Предшественник в направлении d стоит НА delta(d) РАНЬШЕ по позиции:
    // E(+1), S(+cols), W(−1), N(−cols) — совпадает с DirectionType.
    const std::array<int32_t, DIRECTIONS_NUM> pred_delta = {1, cols, -1, -cols};

    queue_scratch.resize(free_cells_count_ + 1);
    size_t queue_head = 0;
    size_t queue_tail = 0;
    dists[pos_to_row_[target_pos]] = 0;
    queue_scratch[queue_tail++] = target_pos;
    while (queue_head < queue_tail) {
        const uint32_t pos = queue_scratch[queue_head++];
        const uint32_t next_dist = static_cast<uint32_t>(dists[pos_to_row_[pos]]) + 1u;
        if (next_dist >= kInvalidDist) {
            continue;
        }
        const uint8_t mask = goal_rows_pred_mask_[pos];
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            if ((mask & (1u << dir)) == 0u) {
                continue;
            }
            const uint32_t pred_pos = static_cast<uint32_t>(
                    static_cast<int32_t>(pos) - pred_delta[dir]);
            const uint32_t pred_row = pos_to_row_[pred_pos];
            if (dists[pred_row] != kUnreached) {
                continue;
            }
            dists[pred_row] = static_cast<uint16_t>(next_dist);
            queue_scratch[queue_tail++] = pred_pos;
        }
    }
}

void HeuristicMatrix::build_goal_row_weighted(
        uint32_t target_pos,
        uint16_t *dists,
        const std::vector<uint16_t> &penalty_by_cell,
        uint32_t max_penalty,
        std::vector<uint32_t> &dist_scratch,
        std::vector<std::vector<uint32_t>> &bucket_scratch) const {
    constexpr uint32_t kUnreachedExact = std::numeric_limits<uint32_t>::max();
    const uint32_t payload_len = free_cells_count_ + 1;
    const int32_t cols = static_cast<int32_t>(get_map().get_cols());
    const std::array<int32_t, DIRECTIONS_NUM> pred_delta = {1, cols, -1, -cols};

    dist_scratch.assign(payload_len, kUnreachedExact);
    // Dial-кольцо: cost ребра ∈ [1, 1+max_penalty] → релаксации ложатся строго
    // ВПЕРЁД в пределах кольца (никогда в текущее ведро) → ведро можно
    // обрабатывать простым индексным проходом.
    const uint32_t ring_size = max_penalty + 2;
    bucket_scratch.resize(ring_size);
    for (auto &bucket : bucket_scratch) {
        bucket.clear();
    }

    dist_scratch[pos_to_row_[target_pos]] = 0;
    bucket_scratch[0].push_back(target_pos);
    size_t pending_entries = 1;
    uint32_t current_dist = 0;
    while (pending_entries > 0) {
        auto &bucket = bucket_scratch[current_dist % ring_size];
        for (size_t entry = 0; entry < bucket.size(); entry++) {
            const uint32_t pos = bucket[entry];
            const uint32_t row_index = pos_to_row_[pos];
            if (dist_scratch[row_index] != current_dist) {
                continue;  // устаревшая запись — клетку уже достали короче
            }
            // Вход в клетку pos по FORWARD стоит 1 + penalty(pos) — как в
            // cell-DHM (штраф на въезд, повороты бесплатны/отсутствуют).
            const uint32_t candidate = current_dist + 1u
                    + static_cast<uint32_t>(penalty_by_cell[pos]);
            const uint8_t mask = goal_rows_pred_mask_[pos];
            for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                if ((mask & (1u << dir)) == 0u) {
                    continue;
                }
                const uint32_t pred_pos = static_cast<uint32_t>(
                        static_cast<int32_t>(pos) - pred_delta[dir]);
                const uint32_t pred_row = pos_to_row_[pred_pos];
                if (candidate < dist_scratch[pred_row]) {
                    dist_scratch[pred_row] = candidate;
                    bucket_scratch[candidate % ring_size].push_back(pred_pos);
                    pending_entries++;
                }
            }
        }
        pending_entries -= bucket.size();
        bucket.clear();
        current_dist++;
    }

    // Сатурация в uint16: недостижимо → kInvalidDist, переполнение хвоста →
    // kInvalidDist−1 («очень далеко», но не «нельзя»).
    for (uint32_t idx = 0; idx < payload_len; idx++) {
        const uint32_t exact = dist_scratch[idx];
        if (exact == kUnreachedExact) {
            dists[idx] = static_cast<uint16_t>(kInvalidDist);
        } else {
            dists[idx] = static_cast<uint16_t>(
                    std::min<uint32_t>(exact, kInvalidDist - 1u));
        }
    }
}

void HeuristicMatrix::build_goal_row_gg_weighted(
        uint32_t target_pos,
        uint16_t *dists,
        std::vector<uint32_t> &dist_scratch,
        std::vector<std::vector<uint32_t>> &bucket_scratch) const {
    constexpr uint32_t kUnreachedExact = std::numeric_limits<uint32_t>::max();
    const uint32_t payload_len = free_cells_count_ + 1;
    const int32_t cols = static_cast<int32_t>(get_map().get_cols());
    const std::array<int32_t, DIRECTIONS_NUM> pred_delta = {1, cols, -1, -cols};

    dist_scratch.assign(payload_len, kUnreachedExact);
    // Dial-кольцо: cost FW-ребра ∈ [1, edge_max_cost] → релаксации ложатся строго
    // ВПЕРЁД в пределах кольца (никогда в текущее ведро) → ведро обрабатывается
    // простым индексным проходом (как build_goal_row_weighted).
    const uint32_t ring_size = goal_rows_edge_max_cost_ + 2;
    bucket_scratch.resize(ring_size);
    for (auto &bucket : bucket_scratch) {
        bucket.clear();
    }

    dist_scratch[pos_to_row_[target_pos]] = 0;
    bucket_scratch[0].push_back(target_pos);
    size_t pending_entries = 1;
    uint32_t current_dist = 0;
    while (pending_entries > 0) {
        auto &bucket = bucket_scratch[current_dist % ring_size];
        for (size_t entry = 0; entry < bucket.size(); entry++) {
            const uint32_t pos = bucket[entry];
            const uint32_t row_index = pos_to_row_[pos];
            if (dist_scratch[row_index] != current_dist) {
                continue;  // устаревшая запись — клетку уже достали короче
            }
            const uint8_t mask = goal_rows_pred_mask_[pos];
            const size_t edge_base = static_cast<size_t>(pos) * DIRECTIONS_NUM;
            for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                if ((mask & (1u << dir)) == 0u) {
                    continue;
                }
                // Вход в pos по FW из соседа лицом dir стоит вес ребра решётки:
                // против полосы — штраф (>1), вдоль полосы — 1.
                const uint32_t candidate = current_dist
                        + static_cast<uint32_t>(goal_rows_edge_cost_[edge_base + dir]);
                const uint32_t pred_pos = static_cast<uint32_t>(
                        static_cast<int32_t>(pos) - pred_delta[dir]);
                const uint32_t pred_row = pos_to_row_[pred_pos];
                if (candidate < dist_scratch[pred_row]) {
                    dist_scratch[pred_row] = candidate;
                    bucket_scratch[candidate % ring_size].push_back(pred_pos);
                    pending_entries++;
                }
            }
        }
        pending_entries -= bucket.size();
        bucket.clear();
        current_dist++;
    }

    for (uint32_t idx = 0; idx < payload_len; idx++) {
        const uint32_t exact = dist_scratch[idx];
        if (exact == kUnreachedExact) {
            dists[idx] = static_cast<uint16_t>(kInvalidDist);
        } else {
            dists[idx] = static_cast<uint16_t>(
                    std::min<uint32_t>(exact, kInvalidDist - 1u));
        }
    }
}

void HeuristicMatrix::sync_targets_astar(
        const std::vector<std::pair<uint32_t, uint32_t>> &agent_target_pairs,
        TimePoint deadline) {
    if (kind_ != Kind::TargetAStar) {
        return;
    }
    ASSERT(graph_, 123, "graph not set");
    // Сериализуем: sync зовётся из нескольких потоков (async persistent round +
    // main + scheduler-BG). Постройку/публикацию новых строк держим под локом,
    // чтобы одна цель не строилась дважды. get()-читатели лок НЕ берут — never-free
    // делает atomic-load опубликованного указателя безопасным без блокировок.
    const std::lock_guard<std::mutex> sync_guard(astar_sync_mutex_);

    // Группируем агентов по цели: target → agent-cells.
    std::unordered_map<uint32_t, std::vector<uint32_t>> target_to_agents;
    target_to_agents.reserve(agent_target_pairs.size());
    for (const auto &pr : agent_target_pairs) {
        const uint32_t agent_pos = pr.first;
        const uint32_t target_pos = pr.second;
        if (target_pos == 0 || target_pos >= matrix_size_ || pos_to_row_[target_pos] == 0) {
            continue;
        }
        if (agent_pos == 0 || agent_pos >= matrix_size_ || pos_to_row_[agent_pos] == 0) {
            continue;
        }
        target_to_agents[target_pos].push_back(agent_pos);
    }

    // build-once + never-free: строим строку цели ТОЛЬКО если её ещё нет
    // (слот == nullptr). Опубликованные строки НЕ пересобираем и НЕ освобождаем в
    // рантайме → указатель вечно валиден для конкурентного get() (UAF невозможен).
    // Память ограничена числом различных целевых клеток за прогон (≤ F).
    std::vector<uint32_t> to_build;
    to_build.reserve(target_to_agents.size());
    for (const auto &kv : target_to_agents) {
        if (astar_rows_[pos_to_row_[kv.first]].load(std::memory_order_relaxed) == nullptr) {
            to_build.push_back(kv.first);
        }
    }

    std::atomic<uint32_t> next_i{0};
    launch_threads(get_config().threads, [&](uint32_t /*thr*/) {
        while (true) {
            const uint32_t i = next_i.fetch_add(1, std::memory_order_relaxed);
            if (i >= to_build.size()) {
                break;
            }
            if (get_now() >= deadline) {
                return;
            }
            const uint32_t t = to_build[i];
            // .at() — const-доступ: operator[] мутировал бы shared-мапу из
            // нескольких потоков (rehash/insert) → data race.
            const std::vector<uint32_t> &agent_cells = target_to_agents.at(t);
            std::vector<uint32_t> agent_nodes;
            agent_nodes.reserve(agent_cells.size() * DIRECTIONS_NUM);
            for (const uint32_t cell : agent_cells) {
                for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                    const uint32_t node = graph_->get_node(Position(cell, dir));
                    if (node != 0) {
                        agent_nodes.push_back(node);
                    }
                }
            }
            // Строим ЛОКАЛЬНО (нет читателей → emplace/rehash безопасны), публикуем
            // compare_exchange (только если слот всё ещё nullptr). Sync сериализован
            // → внутри одного sync цели различны, между sync'ами тот же лок → нет
            // двойной постройки, CAS всегда успешен. Если вдруг нет — выкидываем
            // СВОЮ новую карту (её ещё никто не видел), опубликованную не трогаем.
            AstarRow *row_map = new AstarRow();
            build_row_astar(t, *graph_, max_weight_, agent_nodes, *row_map);
            AstarRow *expected = nullptr;
            if (!astar_rows_[pos_to_row_[t]].compare_exchange_strong(
                    expected, row_map,
                    std::memory_order_release, std::memory_order_relaxed)) {
                delete row_map;
            }
        }
    });
}

namespace {
// AgentBall: клетка агента считается покрытой backward-Dijkstra шаром, если хотя бы
// одна её ориентация-узел лежит в settled-множестве строки. Достаточно для решения
// «шар отстал от агента → пересобрать» и для гарантии-препроцессинга (агент в точной
// зоне). Единичные backward-недостижимые ориентации (one-way тупики) не форсируют
// вечную перестройку — их get() просто деградирует в Manhattan.
[[nodiscard]] bool agent_ball_cell_covered(const HeuristicMatrix::BallRow &covered,
                                           const Graph &graph, uint32_t cell) {
    for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
        const uint32_t node = graph.get_node(Position(cell, dir));
        uint16_t dist = 0;
        if (node != 0 && covered.find(node, dist)) {
            return true;
        }
    }
    return false;
}

// AgentBall: покрыта ли ВСЯ окрестность Manhattan ≤ margin вокруг клетки агента —
// т.е. лежат ли в точной зоне все op-end-кандидаты планировщика (op глубины depth
// смещает клетку максимум на depth). Если у края шара хоть одна свободная клетка
// окрестности не покрыта → шар «отстал», op-end выпадет в Manhattan (неконсистентный
// градиент) → цель надо пересобрать. Строже, чем covered(agent-cell): гарантирует
// консистентность всего горизонта планировщика, а не только точки агента.
[[nodiscard]] bool agent_ball_neighborhood_covered(
        const HeuristicMatrix::BallRow &covered,
        const Graph &graph, uint32_t cell, uint32_t margin) {
    const Map &map = get_map();
    const int32_t rows = static_cast<int32_t>(map.get_rows());
    const int32_t cols = static_cast<int32_t>(map.get_cols());
    const int32_t cr = static_cast<int32_t>((cell - 1) / static_cast<uint32_t>(cols));
    const int32_t cc = static_cast<int32_t>((cell - 1) % static_cast<uint32_t>(cols));
    const int32_t m = static_cast<int32_t>(margin);
    for (int32_t dr = -m; dr <= m; dr++) {
        const int32_t remain = m - (dr < 0 ? -dr : dr);
        for (int32_t dc = -remain; dc <= remain; dc++) {
            const int32_t nr = cr + dr;
            const int32_t nc = cc + dc;
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) {
                continue;
            }
            const uint32_t npos = static_cast<uint32_t>(nr) * static_cast<uint32_t>(cols)
                                  + static_cast<uint32_t>(nc) + 1u;
            if (!map.is_free(npos)) {
                continue;
            }
            if (!agent_ball_cell_covered(covered, graph, npos)) {
                return false;
            }
        }
    }
    return true;
}
} // namespace

void HeuristicMatrix::recompute_agent_balls(
        const std::vector<std::pair<uint32_t, uint32_t>> &agent_target_pairs,
        TimePoint deadline) {
    if (kind_ != Kind::AgentBall) {
        return;
    }
    ASSERT(graph_, 123, "graph not set");
    // Диагностика бюджета (DEBUG-gated): пересчёт идёт синхронно на main-потоке внутри
    // AsyncStepPlanner::launch и делит deadline с солвером → его wall-время = вычет из
    // времени решения. Меряем, чтобы видеть, не голодает ли солвер (см. plan-риск №2).
    const TimePoint recompute_start = get_now();
    // Сериализуем перестройку/публикацию: recompute зовётся из препроцессинга
    // планировщика, конкурентный get()-читатель (scheduler-BG) лок НЕ берёт —
    // never-free делает atomic-load опубликованного/вытесненного указателя безопасным.
    const std::lock_guard<std::mutex> sync_guard(astar_sync_mutex_);

    // Persistent-поле: reclaim НЕ нужен — поля не пересобираются, только доливаются, и
    // освобождаются один раз в деструкторе. Это снимает гонку exchange/delete↔get(),
    // которая роняла rebuild-версию (SEGV на iron).

    // Группируем агентов по цели: target → agent-cells.
    std::unordered_map<uint32_t, std::vector<uint32_t>> target_to_agents;
    target_to_agents.reserve(agent_target_pairs.size());
    for (const auto &pr : agent_target_pairs) {
        const uint32_t agent_pos = pr.first;
        const uint32_t target_pos = pr.second;
        if (target_pos == 0 || target_pos >= matrix_size_ || pos_to_row_[target_pos] == 0) {
            continue;
        }
        if (agent_pos == 0 || agent_pos >= matrix_size_ || pos_to_row_[agent_pos] == 0) {
            continue;
        }
        target_to_agents[target_pos].push_back(agent_pos);
    }

    // Цель попадает в ДОЛИВ, если поля ещё нет ЛИБО у хотя бы одного её агента
    // horizon-окрестность (op глубины depth) вышла за уже покрытую зону. Дистанция
    // цель→узел статична → уже посчитанные клетки поля навсегда корректны; доливаем лишь
    // недостающую кромку вокруг сместившегося агента (старые клетки остаются в поле).
    const uint32_t horizon_margin = get_config().planner.epibt.depth;
    std::vector<uint32_t> to_build;
    to_build.reserve(target_to_agents.size());
    for (const auto &kv : target_to_agents) {
        const uint32_t target_pos = kv.first;
        const BallRow *cur =
                agent_ball_rows_[pos_to_row_[target_pos]].load(std::memory_order_relaxed);
        bool need_build = (cur == nullptr);
        if (!need_build) {
            for (const uint32_t cell : kv.second) {
                if (!agent_ball_neighborhood_covered(*cur, *graph_, cell, horizon_margin)) {
                    need_build = true;
                    break;
                }
            }
        }
        if (need_build) {
            to_build.push_back(target_pos);
        }
    }

    // Параллельный долив (work-stealing по целям). Разные потоки берут РАЗНЫЕ цели →
    // разные поля; в одно поле пишет один поток. Поле не пересобирается и не
    // освобождается — только лениво аллоцируется и append-only доливается.
    std::atomic<uint32_t> next_i{0};
    // Гарантия препроцессинга: агенты, backward-НЕДОСТИЖИМЫЕ из цели по one-way → их
    // клетка не покрыта → get() = rough. Не баг, логируем.
    std::atomic<uint32_t> uncovered_agents{0};
    // Диагностика (DEBUG-gated): суммарный размер посчитанных шаров + цели, чьё поле
    // переполнилось (доливать некуда → часть клеток осталась rough).
    std::atomic<uint64_t> settled_total{0};
    std::atomic<uint32_t> overflow_targets{0};
    launch_threads(get_config().threads, [&](uint32_t /*thr*/) {
        while (true) {
            const uint32_t i = next_i.fetch_add(1, std::memory_order_relaxed);
            if (i >= to_build.size()) {
                break;
            }
            if (get_now() >= deadline) {
                return;
            }
            const uint32_t target_pos = to_build[i];
            const uint32_t row = pos_to_row_[target_pos];
            // Лениво аллоцируем persistent-поле цели (never-free). CAS защищает от
            // повторной аллокации при гонке (в норме цель обрабатывает один поток).
            BallRow *field = agent_ball_rows_[row].load(std::memory_order_acquire);
            if (field == nullptr) {
                BallRow *fresh = new BallRow(agent_ball_field_capacity_);
                BallRow *expected = nullptr;
                if (agent_ball_rows_[row].compare_exchange_strong(expected, fresh,
                        std::memory_order_release, std::memory_order_acquire)) {
                    field = fresh;
                } else {
                    delete fresh;
                    field = expected;
                }
            }
            const std::vector<uint32_t> &agent_cells = target_to_agents.at(target_pos);
            std::vector<uint32_t> agent_nodes;
            agent_nodes.reserve(agent_cells.size() * DIRECTIONS_NUM);
            for (const uint32_t cell : agent_cells) {
                for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                    const uint32_t node = graph_->get_node(Position(cell, dir));
                    if (node != 0) {
                        agent_nodes.push_back(node);
                    }
                }
            }
            // Точный шар вокруг агентов (backward-A* из цели, уважает one-way) → ДОЛИВАЕМ
            // новые узлы в persistent-поле. Повтор уже посчитанного node — no-op (dist
            // статична). Переполнение ёмкости → insert=false (узел остаётся rough).
            std::vector<std::pair<uint32_t, uint16_t>> settled;
            build_row_ball(target_pos, *graph_, max_weight_, agent_ball_radius_,
                           agent_nodes, settled);
            settled_total.fetch_add(settled.size(), std::memory_order_relaxed);
            bool overflowed = false;
            for (const auto &entry : settled) {
                if (!field->insert(entry.first, entry.second)) {
                    overflowed = true;
                }
            }
            if (overflowed) {
                overflow_targets.fetch_add(1, std::memory_order_relaxed);
            }
            for (const uint32_t cell : agent_cells) {
                if (!agent_ball_cell_covered(*field, *graph_, cell)) {
                    uncovered_agents.fetch_add(1, std::memory_order_relaxed);
                }
            }
        }
    });
    const uint32_t uncovered = uncovered_agents.load(std::memory_order_relaxed);
    if (!to_build.empty()) {
        const int64_t recompute_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                get_now() - recompute_start).count();
        const uint64_t settled_sum = settled_total.load(std::memory_order_relaxed);
        DEBUG_LOG("[HM] AgentBall extend: ", to_build.size(), " target-field(s) in ",
                  recompute_ms, " ms, settled_total=", settled_sum, " (avg ",
                  settled_sum / to_build.size(), "/target), uncovered_agents=", uncovered,
                  ", overflow_targets=", overflow_targets.load(std::memory_order_relaxed),
                  " → rough fallback in get()");
    }
}

void HeuristicMatrix::build_row_ball(uint32_t target_pos,
                                     const Graph &graph,
                                     uint32_t max_weight,
                                     uint32_t radius,
                                     const std::vector<uint32_t> &agent_nodes,
                                     std::vector<std::pair<uint32_t, uint16_t>> &out) {
    if (agent_nodes.empty() || max_weight == 0) {
        return;
    }
    const int32_t rows = static_cast<int32_t>(get_map().get_rows());
    const int32_t cols = static_cast<int32_t>(get_map().get_cols());

    // Уникальные клетки агентов — для эвристики h = max(0, min Manhattan − radius).
    // pending — не-снятые agent-nodes для стоп-условия.
    std::unordered_set<uint32_t> pending(agent_nodes.begin(), agent_nodes.end());
    std::vector<std::pair<int32_t, int32_t>> agent_rc;
    {
        std::unordered_set<uint32_t> seen_cells;
        seen_cells.reserve(agent_nodes.size());
        for (const uint32_t node : agent_nodes) {
            const uint32_t p = graph.get_pos(node).get_pos();
            if (seen_cells.insert(p).second) {
                agent_rc.emplace_back(static_cast<int32_t>((p - 1) / cols),
                                      static_cast<int32_t>((p - 1) % cols));
            }
        }
    }
    // h(node) = max(0, min_agent Manhattan − radius). Внутри R-шара агента (Manhattan
    // ≤ radius) h=0 → чистый Dijkstra-фронт (снимает ВСЕ узлы шара, в т.ч. op-end
    // планировщика); вне — A*-коридор к границе шара (не раскрывает лишнего). h ≤
    // истинной дистанции до шара → admissible/consistent (рёбра ≥ 1).
    const auto heuristic = [&](uint32_t node) -> uint32_t {
        const Position pp = graph.get_pos(node);
        const int32_t r = static_cast<int32_t>(pp.get_row());
        const int32_t c = static_cast<int32_t>(pp.get_col());
        uint32_t best = std::numeric_limits<uint32_t>::max();
        for (const auto &rc : agent_rc) {
            const uint32_t dm = static_cast<uint32_t>((r > rc.first ? r - rc.first : rc.first - r)
                                                      + (c > rc.second ? c - rc.second : rc.second - c));
            if (dm < best) {
                best = dm;
            }
        }
        return best > radius ? best - radius : 0u;
    };

    // A* с f = g + h; out — снятые (settled) узлы с ТОЧНОЙ dist до target. Стоп: все
    // agent-nodes сняты, затем ещё пока f ≤ g_max_agent + radius (шар вокруг агента;
    // внутри шара h=0 → f=g, так что порог по f эквивалентен порогу по дистанции).
    using QueueEntry = std::pair<uint32_t, uint32_t>;  // (f, node)
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> open;
    std::unordered_map<uint32_t, uint32_t> best_g;
    // Снятые узлы (stale-check устаревших копий в очереди). `out` копит их как
    // упорядоченный (node, dist) список для последующей упаковки в flat BallRow.
    std::unordered_set<uint32_t> settled_nodes;

    for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
        const uint32_t start = graph.get_node(Position(target_pos, dir));
        if (start == 0) {
            continue;
        }
        best_g[start] = 0u;
        open.emplace(heuristic(start), start);
    }

    // Потолок числа снятых узлов на цель (anti-blowup, как build_row_astar): без него
    // недостижимый в НАПРАВЛЕННОМ backward-графе агент сливает всю достижимую
    // компоненту за один вызов. env LORR_HM_ASTAR_MAX_POPS (default 200000).
    const uint32_t max_pops = []() -> uint32_t {
        const char *m = std::getenv("LORR_HM_ASTAR_MAX_POPS");
        const long n = (m != nullptr && m[0] != '\0') ? std::atol(m) : 200000L;
        return (n < 1) ? 200000u : static_cast<uint32_t>(n);
    }();
    uint32_t pops = 0;
    uint32_t remaining = static_cast<uint32_t>(pending.size());
    uint32_t stop_f = kInvalidDist;  // выставляется, когда все агенты сняты

    auto try_relax = [&](int32_t v_row, int32_t v_col, uint32_t v_dir, uint32_t action,
                         uint32_t node, uint32_t g) {
        if (v_row < 0 || v_row >= rows || v_col < 0 || v_col >= cols) {
            return;
        }
        const uint32_t v_pos = static_cast<uint32_t>(v_row) * static_cast<uint32_t>(cols)
                               + static_cast<uint32_t>(v_col) + 1u;
        if (!get_map().is_free(v_pos)) {
            return;
        }
        const uint32_t v_node = graph.get_node(v_pos, v_dir);
        if (v_node == 0) {
            return;
        }
        // Ребро v→node через action существует ⇔ to_node[v][action]==node (учитывает
        // BLOCKED_WEIGHT / стену / oob — направленный граф).
        if (graph.get_to_node(v_node, action) != node) {
            return;
        }
        const uint32_t new_g = g + graph.get_weight(v_node, action);
        if (new_g >= kInvalidDist) {
            return;
        }
        const auto it = best_g.find(v_node);
        if (it == best_g.end() || new_g < it->second) {
            best_g[v_node] = new_g;
            open.emplace(new_g + heuristic(v_node), v_node);
        }
    };

    while (!open.empty()) {
        const QueueEntry top = open.top();
        open.pop();
        const uint32_t f = top.first;
        const uint32_t node = top.second;
        if (!settled_nodes.insert(node).second) {
            continue;  // уже снят (устаревшая копия в очереди)
        }
        const uint32_t g = best_g[node];
        out.emplace_back(node, static_cast<uint16_t>(g));

        if (remaining > 0) {
            const auto pit = pending.find(node);
            if (pit != pending.end()) {
                pending.erase(pit);
                remaining--;
                if (remaining == 0) {
                    // Последний (макс-g) агент снят: добираем шар на radius по дистанции.
                    stop_f = (g + radius < kInvalidDist) ? (g + radius) : kInvalidDist;
                }
            }
        } else if (f > stop_f) {
            break;  // все агенты + их R-шары покрыты
        }

        if (++pops >= max_pops) {
            break;
        }

        const Position p = graph.get_pos(node);
        const int32_t u_row = static_cast<int32_t>(p.get_row());
        const int32_t u_col = static_cast<int32_t>(p.get_col());
        const uint32_t u_dir = p.get_dir();
        // FORWARD rev (action=0): v.dir = u.dir, v.cell — сосед u.cell против u.dir.
        int32_t fv_row = u_row, fv_col = u_col;
        switch (u_dir) {
            case 0: fv_col = u_col - 1; break;
            case 1: fv_row = u_row - 1; break;
            case 2: fv_col = u_col + 1; break;
            case 3: fv_row = u_row + 1; break;
            default: break;
        }
        try_relax(fv_row, fv_col, u_dir, 0u, node, g);
        // ROTATE rev (action=1): v.cell=u.cell, v.dir=(u.dir+3)&3.
        try_relax(u_row, u_col, (u_dir + 3u) & 3u, 1u, node, g);
        // COUNTER_ROTATE rev (action=2): v.cell=u.cell, v.dir=(u.dir+1)&3.
        try_relax(u_row, u_col, (u_dir + 1u) & 3u, 2u, node, g);
    }
}

void HeuristicMatrix::build_row_astar(uint32_t target_pos,
                                      const Graph &graph,
                                      uint32_t max_weight,
                                      const std::vector<uint32_t> &agent_nodes,
                                      std::unordered_map<uint32_t, uint16_t> &out) {
    if (agent_nodes.empty() || max_weight == 0) {
        return;
    }
    const int32_t rows = static_cast<int32_t>(get_map().get_rows());
    const int32_t cols = static_cast<int32_t>(get_map().get_cols());

    // Уникальные клетки агентов — для A*-эвристики (h = min Manhattan до agent-cell,
    // admissible: каждый шаг стоит ≥1). pending — не-снятые agent-nodes для стопа.
    std::unordered_set<uint32_t> pending(agent_nodes.begin(), agent_nodes.end());
    std::vector<std::pair<int32_t, int32_t>> agent_rc;
    {
        std::unordered_set<uint32_t> seen_cells;
        seen_cells.reserve(agent_nodes.size());
        for (const uint32_t node : agent_nodes) {
            const uint32_t p = graph.get_pos(node).get_pos();
            if (seen_cells.insert(p).second) {
                agent_rc.emplace_back(static_cast<int32_t>((p - 1) / cols),
                                      static_cast<int32_t>((p - 1) % cols));
            }
        }
    }
    const auto heuristic = [&](uint32_t node) -> uint32_t {
        const Position pp = graph.get_pos(node);
        const int32_t r = static_cast<int32_t>(pp.get_row());
        const int32_t c = static_cast<int32_t>(pp.get_col());
        uint32_t best = std::numeric_limits<uint32_t>::max();
        for (const auto &rc : agent_rc) {
            const uint32_t dm = static_cast<uint32_t>((r > rc.first ? r - rc.first : rc.first - r)
                                                      + (c > rc.second ? c - rc.second : rc.second - c));
            if (dm < best) {
                best = dm;
            }
        }
        return best;
    };

    // A*: приоритет f = g + h. best_g — tentative g по touched-узлам (не полная
    // строка); out — снятые (settled) узлы с ТОЧНОЙ dist до target. Стоп: когда
    // все agent-nodes сняты, ещё margin единиц дистанции (окрестность агента для
    // PIBT-кандидатов), env LORR_HM_ASTAR_MARGIN (default 8).
    using QueueEntry = std::pair<uint32_t, uint32_t>;  // (f, node)
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> open;
    std::unordered_map<uint32_t, uint32_t> best_g;

    for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
        const uint32_t start = graph.get_node(Position(target_pos, dir));
        if (start == 0) {
            continue;
        }
        best_g[start] = 0u;
        open.emplace(heuristic(start), start);
    }

    const uint32_t margin = []() -> uint32_t {
        const char *m = std::getenv("LORR_HM_ASTAR_MARGIN");
        const int n = (m != nullptr && m[0] != '\0') ? std::atoi(m) : 8;
        return (n < 0) ? 8u : static_cast<uint32_t>(n);
    }();
    // Жёсткий потолок числа снятых узлов на одну цель. Без него недостижимый в
    // НАПРАВЛЕННОМ backward-графе агент (one-way петля физически связной карты →
    // remaining никогда не 0 → stop_g остаётся kInvalidDist) сливает всю
    // достижимую компоненту (на iron 2.2M узлов) за один build_row_astar, а
    // deadline проверяется лишь МЕЖДУ целями в воркере → tick-бюджет разносит.
    // При достижении потолка недобранные агенты просто получат Manhattan-fallback
    // в get() — та же graceful-деградация, что и «клетка вне окрестности».
    // env LORR_HM_ASTAR_MAX_POPS (default 200000 ≈ с запасом на кластер+margin).
    const uint32_t max_pops = []() -> uint32_t {
        const char *m = std::getenv("LORR_HM_ASTAR_MAX_POPS");
        const long n = (m != nullptr && m[0] != '\0') ? std::atol(m) : 200000L;
        return (n < 1) ? 200000u : static_cast<uint32_t>(n);
    }();
    uint32_t pops = 0;
    uint32_t remaining = static_cast<uint32_t>(pending.size());
    uint32_t stop_g = kInvalidDist;  // выставляется, когда все агенты сняты

    auto try_relax = [&](int32_t v_row, int32_t v_col, uint32_t v_dir, uint32_t action,
                         uint32_t node, uint32_t g) {
        if (v_row < 0 || v_row >= rows || v_col < 0 || v_col >= cols) {
            return;
        }
        const uint32_t v_pos = static_cast<uint32_t>(v_row) * static_cast<uint32_t>(cols)
                               + static_cast<uint32_t>(v_col) + 1u;
        if (!get_map().is_free(v_pos)) {
            return;
        }
        const uint32_t v_node = graph.get_node(v_pos, v_dir);
        if (v_node == 0) {
            return;
        }
        // Ребро v→node через action существует ⇔ to_node[v][action]==node
        // (учитывает BLOCKED_WEIGHT / стену / oob — направленный граф).
        if (graph.get_to_node(v_node, action) != node) {
            return;
        }
        const uint32_t new_g = g + graph.get_weight(v_node, action);
        if (new_g >= kInvalidDist) {
            return;
        }
        const auto it = best_g.find(v_node);
        if (it == best_g.end() || new_g < it->second) {
            best_g[v_node] = new_g;
            open.emplace(new_g + heuristic(v_node), v_node);
        }
    };

    while (!open.empty()) {
        const QueueEntry top = open.top();
        open.pop();
        const uint32_t node = top.second;
        if (out.find(node) != out.end()) {
            continue;  // уже снят (устаревшая копия в очереди)
        }
        const uint32_t g = best_g[node];
        out.emplace(node, static_cast<uint16_t>(g));

        if (remaining > 0) {
            const auto pit = pending.find(node);
            if (pit != pending.end()) {
                pending.erase(pit);
                remaining--;
                if (remaining == 0) {
                    stop_g = g + margin;  // добираем окрестность на margin дистанции
                }
            }
        } else if (g > stop_g) {
            break;  // все агенты + margin покрыты
        }

        // Anti-blowup: недостижимый в направленном графе агент иначе тянул бы
        // полную компоненту. Недобранные узлы → Manhattan-fallback в get().
        if (++pops >= max_pops) {
            break;
        }

        const Position p = graph.get_pos(node);
        const int32_t u_row = static_cast<int32_t>(p.get_row());
        const int32_t u_col = static_cast<int32_t>(p.get_col());
        const uint32_t u_dir = p.get_dir();
        // FORWARD rev (action=0): v.dir = u.dir, v.cell — сосед u.cell против u.dir.
        int32_t fv_row = u_row, fv_col = u_col;
        switch (u_dir) {
            case 0: fv_col = u_col - 1; break;
            case 1: fv_row = u_row - 1; break;
            case 2: fv_col = u_col + 1; break;
            case 3: fv_row = u_row + 1; break;
            default: break;
        }
        try_relax(fv_row, fv_col, u_dir, 0u, node, g);
        // ROTATE rev (action=1): v.cell=u.cell, v.dir=(u.dir+3)&3.
        try_relax(u_row, u_col, (u_dir + 3u) & 3u, 1u, node, g);
        // COUNTER_ROTATE rev (action=2): v.cell=u.cell, v.dir=(u.dir+1)&3.
        try_relax(u_row, u_col, (u_dir + 1u) & 3u, 2u, node, g);
    }
}

// ---------------------------------------------------------------------------
// HeuristicMatrix — internal helpers
// ---------------------------------------------------------------------------

uint32_t HeuristicMatrix::compute_max_weight(const Graph &graph) {
    uint32_t max_weight = 0;
    for (uint32_t node = 1; node < graph.get_nodes_size(); node++) {
        for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
            const uint32_t weight = graph.get_weight(node, action);
            if (weight > max_weight) {
                max_weight = weight;
            }
        }
    }
    return max_weight;
}

// Bucket (Dial's) Dijkstra expansion. `source_pos` is a 1-based map cell; the
// row is computed on the reversed action graph starting from all four
// orientations of the source cell. Distances are written into `dists`.
//
// Correctness of the cyclic ring: at any moment every bucketed node has a
// distance in [cur_dist, cur_dist + max_weight]. Relaxation adds a weight
// w <= max_weight, so the destination distance lands in the same window and
// its `new_dist % bucket_count` slot is distinct from any stale node in the
// ring. Stale copies (left over from decrease-key updates) are filtered by
// the `dists[node] != cur_dist` check when popping.
//
// Storage type uint16_t: ASSERT(new_dist < kInvalidDist) перед записью —
// fail loud если distance не помещается в u16 (kInvalidDist=65535). На наших
// картах с GG=DISABLE max_dist ≤ map_diameter << 65535. С GG=ENABLE
// (PENALTY_WEIGHT=200) на orz max_dist ≈ 2147×200 = 429K — overflow.
void HeuristicMatrix::build_precomputed_half_tables() {
    const uint32_t cols = get_map().get_cols();
    const uint32_t forward_action = static_cast<uint32_t>(ActionType::FORWARD);
    const uint32_t rotate_action = static_cast<uint32_t>(ActionType::ROTATE);
    const uint32_t counter_rotate_action = static_cast<uint32_t>(ActionType::COUNTER_ROTATE);

    node_to_half_row_.assign(stride_, 0u);
    precomputed_half_node_.clear();
    precomputed_half_node_.reserve(stride_ / 2 + DIRECTIONS_NUM + 1);
    precomputed_half_node_.push_back(0);
    for (uint32_t pos = 1; pos < matrix_size_; pos++) {
        if (pos_to_row_[pos] == 0) {
            continue;
        }
        const uint32_t cell_row = (pos - 1) / cols;
        const uint32_t cell_col = (pos - 1) % cols;
        if (((cell_row + cell_col) & 1u) != 0u) {
            continue;
        }
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            const uint32_t node = graph_->get_node(pos, dir);
            if (node == 0) {
                continue;
            }
            node_to_half_row_[node] =
                    static_cast<uint32_t>(precomputed_half_node_.size());
            precomputed_half_node_.push_back(node);
        }
    }
    precomputed_half_stride_ =
            static_cast<uint32_t>(precomputed_half_node_.size());

    // Статика шага восстановления для узлов НЕЧЁТНЫХ клеток: min-стоимость
    // поворотов dir→step_dir (короче из двух дуг 4-цикла, веса ROTATE/CR
    // каждого промежуточного узла, существование рёбер — через to_node, как
    // build_row) + вес FORWARD из (u, step_dir). kInvalidDist = шаг невозможен.
    precomputed_half_step_cost_.assign(
            static_cast<size_t>(stride_) * DIRECTIONS_NUM,
            static_cast<uint16_t>(kInvalidDist));
    precomputed_half_step_target_.assign(
            static_cast<size_t>(stride_) * DIRECTIONS_NUM, 0u);
    for (uint32_t pos = 1; pos < matrix_size_; pos++) {
        if (pos_to_row_[pos] == 0) {
            continue;
        }
        const uint32_t cell_row = (pos - 1) / cols;
        const uint32_t cell_col = (pos - 1) % cols;
        if (((cell_row + cell_col) & 1u) == 0u) {
            continue;
        }
        std::array<uint32_t, DIRECTIONS_NUM> cell_nodes{};
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            cell_nodes[dir] = graph_->get_node(pos, dir);
        }
        const auto rotation_arc_cost = [&](uint32_t from_dir,
                                           uint32_t to_dir) -> uint32_t {
            if (from_dir == to_dir) {
                return 0;
            }
            uint32_t clockwise_cost = 0;
            bool clockwise_valid = true;
            for (uint32_t k = from_dir; k != to_dir; k = (k + 1u) & 3u) {
                const uint32_t next = (k + 1u) & 3u;
                if (cell_nodes[k] == 0 || cell_nodes[next] == 0
                    || graph_->get_to_node(cell_nodes[k], rotate_action)
                               != cell_nodes[next]) {
                    clockwise_valid = false;
                    break;
                }
                clockwise_cost += graph_->get_weight(cell_nodes[k], rotate_action);
            }
            uint32_t counter_cost = 0;
            bool counter_valid = true;
            for (uint32_t k = from_dir; k != to_dir; k = (k + 3u) & 3u) {
                const uint32_t next = (k + 3u) & 3u;
                if (cell_nodes[k] == 0 || cell_nodes[next] == 0
                    || graph_->get_to_node(cell_nodes[k], counter_rotate_action)
                               != cell_nodes[next]) {
                    counter_valid = false;
                    break;
                }
                counter_cost += graph_->get_weight(cell_nodes[k], counter_rotate_action);
            }
            if (!clockwise_valid && !counter_valid) {
                return kInvalidDist;
            }
            if (!clockwise_valid) {
                return counter_cost;
            }
            if (!counter_valid) {
                return clockwise_cost;
            }
            return std::min(clockwise_cost, counter_cost);
        };
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            const uint32_t node = cell_nodes[dir];
            if (node == 0) {
                continue;
            }
            const size_t step_base = static_cast<size_t>(node) * DIRECTIONS_NUM;
            for (uint32_t step_dir = 0; step_dir < DIRECTIONS_NUM; step_dir++) {
                const uint32_t step_node = cell_nodes[step_dir];
                if (step_node == 0) {
                    continue;
                }
                const uint32_t forward_node =
                        graph_->get_to_node(step_node, forward_action);
                if (forward_node == 0) {
                    continue;
                }
                const uint32_t forward_half = node_to_half_row_[forward_node];
                if (forward_half == 0) {
                    continue;
                }
                const uint32_t rotation_cost = rotation_arc_cost(dir, step_dir);
                if (rotation_cost >= kInvalidDist) {
                    continue;
                }
                const uint32_t total_cost = rotation_cost
                        + graph_->get_weight(step_node, forward_action);
                ASSERT(total_cost < kInvalidDist, 237,
                       "precomputed half: step cost overflow uint16");
                precomputed_half_step_cost_[step_base + step_dir] =
                        static_cast<uint16_t>(total_cost);
                precomputed_half_step_target_[step_base + step_dir] = forward_half;
            }
        }
    }
}

#ifdef LORR_ENABLE_ASSERT
void HeuristicMatrix::verify_precomputed_half_row(const uint16_t *row_dists,
                                                  const uint16_t *full_dists,
                                                  uint32_t target_pos) const {
    constexpr uint32_t kSampleStride = 997;
    uint32_t seen_odd_nodes = 0;
    for (uint32_t node = 1; node < stride_; node++) {
        if (node_to_half_row_[node] != 0) {
            continue;
        }
        const uint32_t node_pos = graph_->get_pos(node).get_pos();
        if (node_pos == target_pos) {
            continue;
        }
        seen_odd_nodes++;
        if (seen_odd_nodes % kSampleStride != 0u) {
            continue;
        }
        const uint32_t reconstructed = precomputed_half_reconstruct(row_dists, node);
        const uint32_t exact = static_cast<uint32_t>(full_dists[node]);
        ASSERT(reconstructed == exact, 238,
               "precomputed half: reconstruction mismatch node=" + std::to_string(node)
                       + " reconstructed=" + std::to_string(reconstructed)
                       + " exact=" + std::to_string(exact)
                       + " target=" + std::to_string(target_pos));
    }
}
#endif  // LORR_ENABLE_ASSERT

void HeuristicMatrix::build_row(uint32_t source_pos,
                                const Graph &graph,
                                uint32_t max_weight,
                                uint16_t *dists) {
    const uint32_t nodes_count = graph.get_nodes_size();
    std::fill_n(dists, nodes_count, static_cast<uint16_t>(kInvalidDist));

    // Backward Dijkstra: для каждого узла `node` находим предшественников
    // `v` таких, что forward edge v→node существует через `action`, и
    // релаксируем dist[v]. Раньше предшественник находился через chain из
    // 5 forward actions (R-R-F-R-R для FORWARD rev), но эта эвристика валидна
    // только для симметричного GG: если у `node`-cell в opposite dir заблокирован
    // FORWARD, chain рвётся, хотя само backward-ребро legit существует.
    // Direct enumeration: вычисляем (v.cell, v.dir) геометрически и проверяем
    // forward edge v→node через `to_node[v][action] == node`. Это корректно и
    // для асимметричных GG (направленные блокировки).
    const int32_t rows = static_cast<int32_t>(get_map().get_rows());
    const int32_t cols = static_cast<int32_t>(get_map().get_cols());

    auto relax_neighbours = [&](uint32_t node, uint32_t cur_dist, auto &&on_relaxed) {
        const Position p = graph.get_pos(node);
        const int32_t u_row = static_cast<int32_t>(p.get_row());
        const int32_t u_col = static_cast<int32_t>(p.get_col());
        const uint32_t u_dir = p.get_dir();

        auto try_relax = [&](int32_t v_row, int32_t v_col, uint32_t v_dir, uint32_t action) {
            if (v_row < 0 || v_row >= rows || v_col < 0 || v_col >= cols) {
                return;
            }
            const uint32_t v_pos = static_cast<uint32_t>(v_row) * static_cast<uint32_t>(cols)
                                   + static_cast<uint32_t>(v_col) + 1;
            if (!get_map().is_free(v_pos)) {
                return;
            }
            const uint32_t v_node = graph.get_node(v_pos, v_dir);
            if (!v_node) {
                return;
            }
            // Forward edge v→node через `action` существует тогда и только
            // тогда, когда `to_node[v][action] == node` (учитывает все
            // блокировки: BLOCKED_WEIGHT, стена-target, out-of-bounds).
            if (graph.get_to_node(v_node, action) != node) {
                return;
            }
            const uint32_t weight = graph.get_weight(v_node, action);
            ASSERT(weight <= max_weight, 177, "edge weight exceeds max_weight");
            const uint32_t new_dist = cur_dist + weight;
            ASSERT(new_dist < kInvalidDist, 182,
                   "build_row: distance overflow uint16 — likely GraphGuidance "
                   "with PENALTY_WEIGHT on long path. Use Kind::Manhattan / Kind::ALT "
                   "or extend storage to uint32_t.");
            if (dists[v_node] > new_dist) {
                const bool was_first = (dists[v_node] == kInvalidDist);
                dists[v_node] = static_cast<uint16_t>(new_dist);
                on_relaxed(v_node, new_dist, was_first);
            }
        };

        // FORWARD rev (action=0): v.dir = u.dir, v.cell — сосед u.cell в
        // направлении (u.dir + 2) & 3 (т.е. forward(v, FORWARD) = u).
        // dirs: 0=EAST(+col), 1=SOUTH(+row), 2=WEST(-col), 3=NORTH(-row).
        {
            int32_t v_row = u_row, v_col = u_col;
            switch (u_dir) {
                case 0: v_col = u_col - 1; break;  // EAST: predecessor at WEST
                case 1: v_row = u_row - 1; break;  // SOUTH: predecessor at NORTH
                case 2: v_col = u_col + 1; break;  // WEST: predecessor at EAST
                case 3: v_row = u_row + 1; break;  // NORTH: predecessor at SOUTH
                default: break;
            }
            try_relax(v_row, v_col, u_dir, 0);
        }
        // ROTATE rev (action=1): forward(v, ROTATE) = u → v.dir = (u.dir-1)&3.
        try_relax(u_row, u_col, (u_dir + 3u) & 3u, 1);
        // COUNTER_ROTATE rev (action=2): forward(v, CR) = u → v.dir = (u.dir+1)&3.
        try_relax(u_row, u_col, (u_dir + 1u) & 3u, 2);
    };

    // Cell-level проверка: HM-Dijkstra (с учётом GG) должен достать каждую
    // клетку, которая физически достижима walls-only BFS-ом. Если physical
    // reachable, но HM не достал ни одну ориентацию — GG излишне блокирует
    // часть графа (например, BLOCKED_WEIGHT на критическом ребре отрезал
    // подграф, до которого через walls спокойно дойти).
    //
    // На многокомпонентных физически картах (iron: 47 связных компонент)
    // physical-BFS от source_pos покрывает только свою компоненту — клетки
    // в других компонентах НЕ проверяются и `kInvalidDist` для них допустим.
    // Это и есть разница с предыдущей версией: раньше верификатор требовал
    // достижимости каждого валидного узла, и на iron loud-fail'ил процесс
    // на первом же `build_row` (мини-компонент 6 cells на row=124).
    //
    // Сообщение содержит человеко-читаемые координаты (row, col) физически
    // достижимой, но HM-недостижимой клетки + старта Dijkstra — чтобы в
    // GG editor быстро найти over-blocking.
#ifdef LORR_ENABLE_ASSERT
    auto verify_all_reachable = [&]() {
        const std::vector<bool> physical = physical_bfs_reachable_cells(source_pos, get_map());
        const Position src_pos(source_pos, 0);
        const uint32_t src_r = src_pos.get_row();
        const uint32_t src_c = src_pos.get_col();
        const uint32_t cols = get_map().get_cols();
        const uint32_t map_size = static_cast<uint32_t>(physical.size());
        for (uint32_t pos = 1; pos < map_size; pos++) {
            if (!physical[pos]) {
                continue;
            }
            bool any_reached = false;
            for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                const uint32_t node = graph.get_node(pos, dir);
                if (node != 0 && dists[node] != kInvalidDist) {
                    any_reached = true;
                    break;
                }
            }
            if (!any_reached) {
                const uint32_t r = (pos - 1) / cols;
                const uint32_t c = (pos - 1) % cols;
                const std::string msg =
                    "HeuristicMatrix::build_row: GG over-blocks — cell (r="
                    + std::to_string(r) + ", c=" + std::to_string(c)
                    + ") is physically reachable from start (r="
                    + std::to_string(src_r) + ", c=" + std::to_string(src_c)
                    + ") through walls-only BFS, but no HM orientation reaches it";
                ASSERT(false, 178, msg);
            }
        }
    };
#endif

    // max_weight == 0 would mean an empty graph. Seed the starting nodes and
    // return — with no edges nothing else is reachable.
    if (max_weight == 0) {
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            const uint32_t start_node = graph.get_node(Position(source_pos, dir));
            dists[start_node] = 0u;
        }
        // Не вызываем verify_all_reachable — degenerate-case без edges,
        // ожидаемо unreachable все, кроме сидов.
        return;
    }

    // Uniform weight = 1 → plain BFS through a FIFO queue. Avoids the bucket
    // ring bookkeeping entirely and is the common path when graph guidance
    // is disabled.
    if (max_weight == 1) {
        std::queue<uint32_t> queue;
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            const uint32_t start_node = graph.get_node(Position(source_pos, dir));
            if (dists[start_node] == kInvalidDist) {
                dists[start_node] = 0u;
                queue.push(start_node);
            }
        }
        while (!queue.empty()) {
            const uint32_t node = queue.front();
            queue.pop();
            const uint32_t cur_dist = dists[node];
            relax_neighbours(node, cur_dist,
                             [&](uint32_t to, uint32_t /*new_dist*/, bool /*was_first*/) {
                                 // Uniform weight == 1: every first relaxation
                                 // is already optimal, decrease-key never
                                 // happens. Just enqueue.
                                 queue.push(to);
                             });
        }
#ifdef LORR_ENABLE_ASSERT
        verify_all_reachable();
#endif
        return;
    }

    // Dial's algorithm: bucket ring of size max_weight + 1. Stale copies from
    // decrease-key updates stay in the ring but are filtered at pop time via
    // the `dists[node] != cur_dist` check.
    //
    // thread_local scratch (todo §1.4.2): переиспользуем bucket-кольцо между
    // вызовами в одном потоке. Каждый build_row на одной карте имеет один и
    // тот же bucket_count, так что resize/clear даёт практически free reuse.
    // На launch_threads-параллели каждый поток держит свой scratch.
    const uint32_t bucket_count = max_weight + 1;
    thread_local std::vector<std::vector<uint32_t>> buckets;
    if (buckets.size() < bucket_count) {
        buckets.resize(bucket_count);
    }
    for (uint32_t i = 0; i < bucket_count; i++) {
        buckets[i].clear();
    }

    uint32_t alive = 0;
    for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
        const uint32_t start_node = graph.get_node(Position(source_pos, dir));
        if (dists[start_node] == kInvalidDist) {
            dists[start_node] = 0u;
            buckets[0].push_back(start_node);
            alive++;
        }
    }

    uint32_t cur_dist = 0;
    while (alive > 0) {
        uint32_t idx = cur_dist % bucket_count;
        // Bucket ring is guaranteed non-empty as long as `alive > 0`: any
        // live node has a tentative distance within [cur_dist, cur_dist +
        // max_weight], so advancing by at most max_weight steps lands on it.
        while (buckets[idx].empty()) {
            cur_dist++;
            idx = cur_dist % bucket_count;
        }

        const uint32_t node = buckets[idx].back();
        buckets[idx].pop_back();

        // Stale copy from a decrease-key update — skip without touching
        // `alive` (the fresher copy still sits in a later bucket).
        if (dists[node] != cur_dist) {
            continue;
        }

        alive--;
        relax_neighbours(node, cur_dist,
                         [&](uint32_t to, uint32_t new_dist, bool was_first_relaxation) {
                             buckets[new_dist % bucket_count].push_back(to);
                             if (was_first_relaxation) {
                                 alive++;
                             }
                             // Decrease-key (was_first_relaxation == false):
                             // the stale copy still sits in an earlier
                             // bucket; it will be filtered at pop time via
                             // `dists[node] != cur_dist`. `alive` stays
                             // unchanged because the node was already live.
                         });
    }
#ifdef LORR_ENABLE_ASSERT
    verify_all_reachable();
#endif
}

// ---------------------------------------------------------------------------
// ALT — farthest-point landmark sampling
// ---------------------------------------------------------------------------
//
// Жадный pick: первый landmark = первая valid cell (roughly map start).
// Следующий = клетка с максимальной min-distance до уже выбранных.
// BFS в node-space через build_row, потом collapse to per-cell min-orientation.

std::vector<uint32_t> HeuristicMatrix::pick_landmarks(const Graph &graph,
                                                      uint32_t map_size,
                                                      uint32_t /*cols*/,
                                                      uint32_t k,
                                                      uint32_t max_weight,
                                                      uint32_t hint_cell) {
    std::vector<uint32_t> picked;
    picked.reserve(k);

    if (k == 0 || map_size <= 1) {
        return picked;
    }

    const uint32_t stride = graph.get_nodes_size();

    // running_min_cell[cell] = min over picked landmarks of dist(cell → landmark).
    // Используется чтобы выбрать следующий «дальше всех». Cell-indexed.
    std::vector<uint32_t> running_min_cell(map_size, kInvalidDist);

    // Scratch buffer для одной BFS-row.
    std::vector<uint16_t> row(stride, static_cast<uint16_t>(kInvalidDist));

    // Стартовый landmark:
    //   1) hint_cell (если задан, e.g. позиция первого агента) — приоритет;
    //   2) cell из крупнейшей физической компоненты walls-only графа;
    //   3) первая raster-valid cell (fallback).
    //
    // На single-component картах (warehouse, room, maze, random, simple,
    // city, orz) все три варианта дают одну и ту же cell — поведение
    // идентично прежнему. На multi-component (iron: 47 компонент)
    // raster-first попадает в маленькую 4.83%, поэтому шаг 2 критичен:
    // он гарантирует landmark в основной 95.11% компоненте, где
    // verify_agents_connected / verify_new_tasks_connected подтверждают агентов и tasks.
    uint32_t first = 0;
    if (hint_cell != 0 && hint_cell < map_size && Position(hint_cell, 0).is_valid()) {
        first = hint_cell;
    } else {
        first = find_largest_component_first_cell(get_map());
        if (first == 0) {
            for (uint32_t c = 1; c < map_size; c++) {
                if (Position(c, 0).is_valid()) {
                    first = c;
                    break;
                }
            }
        }
    }
    if (first == 0) {
        return picked;
    }

    auto bfs_and_update = [&](uint32_t l_cell) {
        std::fill(row.begin(), row.end(), static_cast<uint16_t>(kInvalidDist));
        build_row(l_cell, graph, max_weight, row.data());
        // Collapse to per-cell min over 4 orientations + update running_min_cell.
        for (uint32_t cell = 1; cell < map_size; cell++) {
            if (!Position(cell, 0).is_valid()) {
                continue;
            }
            uint32_t best = kInvalidDist;
            for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                const uint32_t node = graph.get_node(Position(cell, dir));
                if (node == 0) {
                    continue;
                }
                const uint32_t d = static_cast<uint32_t>(row[node]);
                if (d < best) {
                    best = d;
                }
            }
            if (best < running_min_cell[cell]) {
                running_min_cell[cell] = best;
            }
        }
    };

    picked.push_back(first);
    bfs_and_update(first);

    while (picked.size() < k) {
        // Находим клетку с максимальной running_min_cell — самая «удалённая» от
        // всех уже выбранных. Не достижимые (kInvalidDist) пропускаем.
        uint32_t best_cell = 0;
        uint32_t best_dist = 0;
        for (uint32_t c = 1; c < map_size; c++) {
            const uint32_t d = running_min_cell[c];
            if (d == kInvalidDist) {
                continue;
            }
            if (d > best_dist) {
                best_dist = d;
                best_cell = c;
            }
        }
        if (best_cell == 0 || best_dist == 0) {
            // Все достижимые клетки уже близко к существующим landmark'ам —
            // дальнейшая выборка не несёт новой информации.
            break;
        }
        picked.push_back(best_cell);
        bfs_and_update(best_cell);
    }
    return picked;
}


// ---------------------------------------------------------------------------
// Global accessor & factory
// ---------------------------------------------------------------------------

namespace {
std::unique_ptr<HeuristicMatrix> g_hm;
} // namespace

// BlockPDB block size — env LORR_HM_BLOCK_SIZE (clamp [2,64]), default kBlockSize.
// Меньше блок → точнее локальный градиент (within-block Manhattan zone уже), но
// матрица растёт как (cells/block)². Затрагивает только iron (BlockPDB backend).
uint32_t HeuristicMatrix::configured_block_size() {
    static const uint32_t v = []() -> uint32_t {
        const char *p = std::getenv("LORR_HM_BLOCK_SIZE");
        if (p == nullptr || p[0] == '\0') {
            return kBlockSize;
        }
        const int n = std::atoi(p);
        if (n < 2 || n > 64) {
            return kBlockSize;
        }
        return static_cast<uint32_t>(n);
    }();
    return v;
}

void init_hm(const Graph &graph, uint32_t landmark_hint) {
    // Free-cell count: graph nodes = 1 + 4 * F (one reserved NONE + four
    // orientations per free cell).
    const uint64_t F = (graph.get_nodes_size() - 1) / 4;
    const uint64_t row_bytes = static_cast<uint64_t>(graph.get_nodes_size()) * sizeof(uint16_t);
    const uint64_t precomputed_bytes = F * row_bytes;

    // Политика выбора backend-а — по MapType:
    //   * IRON_HARVEST (F=2.2M) — Precomputed = 37 TB даже с u16, не лезет.
    //     Дефолт GoalRows (goal_rows, см. гейт выше); fallback ClusterPDB/ALT.
    //   * GAME (orz900d, F=96K) — Precomputed u16 = 74.7 GiB НЕ влезает в 64 GB
    //     eval-RAM. Дефолт Precomputed HALF-NODES (precomputed_half_nodes,
    //     37.4 GiB — узлы чётных клеток + точное восстановление нечётных).
    //     LORR_HM_PRECOMPUTED_HALF=0 → GoalRows-directed (goal_rows_game,
    //     ~0.77 ГБ строк, scheduler на Manhattan-guard — режим #83); оба off →
    //     полный Precomputed (нужен сервер ≥128 ГБ).
    //   * Все остальные (random*, simple, warehouse*, room*, maze*, city) —
    //     Precomputed (≤ 18 GiB на Boston при u16, влезает в 64 GB).
    //
    // Force-overrides (для experiments): через config параметры
    // manhattan_fallback_cells / alt_landmarks, и кастомный enum override
    // можно добавить позже если нужен Lazy.
    const MapType mt = get_map_type();
    HeuristicMatrix::Kind kind;
    // TargetAStar (env LORR_HM_TARGET_ASTAR=1): направленный ТОЧНЫЙ heuristic
    // только для окрестностей агентов (backward-A* цель→агент, unordered_map).
    // Мотивация: BlockPDB на iron direction-blind → агент залипает у GG one-way;
    // TargetAStar уважает one-way точно у агента, а scheduler получает Manhattan.
    // Дёшево по памяти (только пройденные узлы), поэтому доступен и на iron.
    {
        const char *ta = std::getenv("LORR_HM_TARGET_ASTAR");
        if (ta != nullptr && ta[0] == '1') {
            g_hm = std::make_unique<HeuristicMatrix>(graph, HeuristicMatrix::Kind::TargetAStar,
                                                     landmark_hint);
            DEBUG_LOG("[HM] TargetAStar backend forced (LORR_HM_TARGET_ASTAR=1) on map_type=",
                      map_type_to_string(mt));
            return;
        }
    }
    // ⚠⚠ AgentBall (env LORR_HM_AGENT_BALL=1 ЛИБО config.agent_ball_block_fallback /
    // env LORR_HM_AGENT_BALL_PDB=1): backward-Dijkstra шар точной dist вокруг агента.
    // DEFAULT-OFF И СЛОМАН НА IRON — НЕ ВКЛЮЧАТЬ на IRON_HARVEST. На iron этот backend:
    //   (1) КРАШИТ (SEGV, heap corruption в Simulator::move) — latent data race, которую
    //       не убили ни never-free, ни atomic write-once слоты; ASAN чист, TSan на iron не
    //       стартует. Тот же дизайн-тупик, что TargetAStar (results.md §0b, §0a).
    //   (2) БЮДЖЕТ: пересчёт 8-11s ≫ 3s step-budget (≈10000 A*-шаров/boundary).
    //   (3) GRIDLOCK: mixing точное/rough ломает жадный EPIBTX → 97.8% агентов встают.
    // На dense/rand РАБОТАЕТ (−4.6%) — оставлен для экспериментов на мелких картах, не iron.
    // Разбор: readme/heuristics/results.md §0a; фикс-задача: readme/todo.md.
    // Промах → Manhattan × max_weight, либо (с agent_ball_block_fallback) BlockPDB-пришивка.
    {
        const char *ab = std::getenv("LORR_HM_AGENT_BALL");
        const bool ab_env = (ab != nullptr && ab[0] == '1');
        if (ab_env || get_config().heuristic_matrix.agent_ball_block_fallback) {
            g_hm = std::make_unique<HeuristicMatrix>(graph, HeuristicMatrix::Kind::AgentBall,
                                                     landmark_hint);
            DEBUG_LOG("[HM] AgentBall backend forced (LORR_HM_AGENT_BALL/_PDB) on map_type=",
                      map_type_to_string(mt), " block_fallback=",
                      get_config().heuristic_matrix.agent_ball_block_fallback);
            return;
        }
    }

    // GoalRows (задача 40, env LORR_HM_GOAL_ROWS=1 / config goal_rows, iron-only;
    // LORR_HM_GOAL_ROWS_FORCE=1 — на любой карте для отладки): точный НАПРАВЛЕННЫЙ
    // per-goal HM. Полная per-cell строка на активную цель (≈4.4 МБ × ≤10k целей ≈
    // 44 ГБ на iron) уважает GG one-way через FW-рёбра Graph и убирает рыхлость
    // min-over-pairs кластеров. Scheduler выведен в Manhattan (hm_scheduler_thread).
    {
        const char *force_env = std::getenv("LORR_HM_GOAL_ROWS_FORCE");
        const bool force_any_map = (force_env != nullptr && force_env[0] == '1');
        const bool goal_rows_iron =
                get_config().heuristic_matrix.goal_rows && mt == MapType::IRON_HARVEST;
        // GAME (orz900d): Precomputed = (F+1)×stride×2B ≈ 74.7 ГБ (F=96603) не
        // влезает в 64 ГБ eval-RAM. GoalRows держит строки только под активные
        // цели (orz 4000 × 193 КБ ≈ 0.77 ГБ) — та же матрица, что на iron.
        // precomputed_half_nodes приоритетнее: полный Precomputed в half-nodes
        // хранении (37.4 ГБ) возвращает точный HM всем потокам и целям
        // (GoalRows-цена = scheduler на Manhattan-guard + ramp-up). GoalRows —
        // fallback через LORR_HM_PRECOMPUTED_HALF=0.
        const bool goal_rows_game =
                get_config().heuristic_matrix.goal_rows_game && mt == MapType::GAME
                && !get_config().heuristic_matrix.precomputed_half_nodes;
        if (force_any_map || goal_rows_iron || goal_rows_game) {
            g_hm = std::make_unique<HeuristicMatrix>(graph, HeuristicMatrix::Kind::GoalRows,
                                                     landmark_hint);
            DEBUG_LOG("[HM] GoalRows backend on map_type=", map_type_to_string(mt),
                      force_any_map ? " (LORR_HM_GOAL_ROWS_FORCE=1)"
                                    : (goal_rows_game ? " (goal_rows_game=1)" : " (goal_rows=1)"));
            return;
        }
    }

    if (mt == MapType::IRON_HARVEST) {
        // На iron Precomputed (= F * 4F * 2B = 37 TB) не помещается. Раньше
        // использовали ALT с K landmark'ов: давало bogus 0 для cross-component
        // и был нестабильным на multi-component карте (47 связных компонент).
        //
        // Сейчас по умолчанию — BlockPDB: точная walls-only матрица расстояний
        // между блоками 16×16 cells. Iron 1800×1912 → 113×120 = 13560 блоков;
        // u16 матрица = 368 MB. Build ~5-15s параллельно. get() = O(1).
        // alt_landmarks=0 → fallback на Manhattan.
        const uint32_t k = get_config().heuristic_matrix.alt_landmarks;
        if (k == 0) {
            kind = HeuristicMatrix::Kind::Manhattan;
            DEBUG_LOG("[HM] Manhattan backend: map_type=", map_type_to_string(mt),
                      " (F=", F, ", LORR_HM_ALT_LANDMARKS=0 → no precomputed HM)");
        } else {
            kind = HeuristicMatrix::Kind::BlockPDB;
            const uint64_t bsz = get_config().heuristic_matrix.blockpdb_rotation_aware
                    ? get_config().heuristic_matrix.blockpdb_rotation_block_size
                    : HeuristicMatrix::configured_block_size();
            const uint64_t block_rows = (static_cast<uint64_t>(get_map().get_rows())
                                          + bsz - 1) / bsz;
            const uint64_t block_cols = (static_cast<uint64_t>(get_map().get_cols())
                                          + bsz - 1) / bsz;
            const uint64_t num_blocks = block_rows * block_cols;
            const uint64_t bd_bytes = num_blocks * num_blocks * sizeof(uint16_t);
            DEBUG_LOG("[HM] BlockPDB backend: map_type=", map_type_to_string(mt),
                      " (F=", F, ", grid=", block_rows, "×", block_cols,
                      " = ", num_blocks, " blocks, matrix ~",
                      (bd_bytes >> 20), " MiB)");
        }
    } else if (mt == MapType::GAME) {
        // orz900d: дефолт = Precomputed в half-nodes хранении (37.4 ГБ вместо
        // 74.7, конструктор включает по precomputed_half_nodes && GAME) —
        // точный direction-aware HM для всех целей и потоков. При
        // LORR_HM_PRECOMPUTED_HALF=0 сюда не попадаем (GoalRows-гейт выше);
        // полный storage — только если выключены ОБА (A/B на сервере ≥128 ГБ).
        kind = HeuristicMatrix::Kind::Precomputed;
        DEBUG_LOG("[HM] Precomputed backend (u16): map_type=", map_type_to_string(mt),
                  " (полный ~", (precomputed_bytes >> 30), " GiB, half-nodes=",
                  get_config().heuristic_matrix.precomputed_half_nodes,
                  ", F=", F, ")");
    } else {
        kind = HeuristicMatrix::Kind::Precomputed;
        DEBUG_LOG("[HM] Precomputed backend: map_type=", map_type_to_string(mt),
                  " (~", (precomputed_bytes >> 20), " MiB, F=", F, ")");
    }

    // Эксперимент-override (НЕ submission): форсировать BlockPDB на любой карте
    // (env LORR_HM_FORCE_BLOCKPDB=1). Нужен для отладки BlockPDB на random
    // (rand-A), где доступен точный Precomputed как эталон «что должно быть».
    {
        const char *force_bpdb = std::getenv("LORR_HM_FORCE_BLOCKPDB");
        if (force_bpdb != nullptr && force_bpdb[0] == '1'
            && kind != HeuristicMatrix::Kind::BlockPDB) {
            kind = HeuristicMatrix::Kind::BlockPDB;
            DEBUG_LOG("[HM] LORR_HM_FORCE_BLOCKPDB=1 → BlockPDB backend forced on map_type=",
                      map_type_to_string(mt));
        }
    }

    if (kind == HeuristicMatrix::Kind::ALT && landmark_hint != 0) {
        const uint32_t cols = get_map().get_cols();
        const uint32_t r = (landmark_hint - 1) / cols;
        const uint32_t c = (landmark_hint - 1) % cols;
        DEBUG_LOG("[HM] ALT: landmark_hint=(r=", r, ", c=", c,
                  ") provided — pick_landmarks will start from agent 0's cell");
    }
    g_hm = std::make_unique<HeuristicMatrix>(graph, kind, landmark_hint);

    // Задача 1: на картах с точным Precomputed (random/simple/...) сверяем
    // BlockPDB-оценку с настоящим HM. Гейт env LORR_HM_BLOCKPDB_VALIDATE=1 —
    // строит ВТОРОЙ локальный BlockPDB-инстанс и печатает покомпонентный разрыв.
    // Default-off → ноль накладных в submission.
    if (kind == HeuristicMatrix::Kind::Precomputed) {
        const char *validate_env = std::getenv("LORR_HM_BLOCKPDB_VALIDATE");
        if (validate_env != nullptr && validate_env[0] == '1') {
            DEBUG_LOG("[HM] LORR_HM_BLOCKPDB_VALIDATE=1 → building local BlockPDB "
                      "to validate against Precomputed");
            const HeuristicMatrix block_pdb(graph, HeuristicMatrix::Kind::BlockPDB);
            block_pdb.validate_blockpdb_against_exact(*g_hm);
        }
    }
}

HeuristicMatrix &get_hm() {
    ASSERT(g_hm != nullptr, 124, "get_hm() called before init_hm()");
    return *g_hm;
}

namespace {

// Маска наибольшей физической компоненты карты (walls-only). Зависит только от
// стен → строится один раз и переиспользуется проверками агентов и задач.
struct LargestComponentMask {
    std::vector<bool> reachable;
    uint32_t first_cell = 0;
    uint32_t count = 0;
    uint32_t row = 0;
    uint32_t col = 0;
};

const LargestComponentMask &largest_component_mask() {
    static const LargestComponentMask mask = []() {
        LargestComponentMask m;
        const Map &map = get_map();
        m.first_cell = find_largest_component_first_cell(map);
        if (m.first_cell != 0) {
            m.reachable = physical_bfs_reachable_cells(m.first_cell, map);
            const uint32_t cols = map.get_cols();
            m.row = (m.first_cell - 1) / cols;
            m.col = (m.first_cell - 1) % cols;
            for (size_t pos = 1; pos < m.reachable.size(); pos++) {
                if (m.reachable[pos]) {
                    m.count++;
                }
            }
            DEBUG_LOG("[HM] largest physical component at (r=", m.row, ", c=",
                      m.col, ") covers ", m.count, " free cells");
        } else {
            DEBUG_LOG("[HM] largest_component_mask: map has no free cell");
        }
        return m;
    }();
    return mask;
}

} // namespace

void verify_agents_connected(const SharedEnvironment &env) {
    if (env.curr_states.empty()) {
        return;
    }
    const LargestComponentMask &mask = largest_component_mask();
    if (mask.first_cell == 0) {
        return;
    }
    const uint32_t cols = get_map().get_cols();

    for (size_t i = 0; i < env.curr_states.size(); i++) {
        const int loc = env.curr_states[i].location;
        if (loc < 0) {
            continue;
        }
        const uint32_t pos = static_cast<uint32_t>(loc) + 1;
        if (pos >= mask.reachable.size() || !mask.reachable[pos]) {
            const uint32_t r = static_cast<uint32_t>(loc) / cols;
            const uint32_t c = static_cast<uint32_t>(loc) % cols;
            const std::string msg =
                "Agent " + std::to_string(i) + " at (r=" + std::to_string(r)
                + ", c=" + std::to_string(c)
                + ") is NOT in the largest physical component (at r="
                + std::to_string(mask.row) + ", c=" + std::to_string(mask.col) + ", "
                + std::to_string(mask.count) + " cells)";
            ASSERT(false, 200, msg);
        }
    }
}

void verify_new_tasks_connected(const SharedEnvironment &env) {
    if (env.new_tasks.empty()) {
        return;
    }
    const LargestComponentMask &mask = largest_component_mask();
    if (mask.first_cell == 0) {
        return;
    }
    const uint32_t cols = get_map().get_cols();

    for (const int task_id : env.new_tasks) {
        const auto it = env.task_pool.find(task_id);
        if (it == env.task_pool.end()) {
            continue;
        }
        const Task &task = it->second;
        for (size_t li = 0; li < task.locations.size(); li++) {
            const int loc = task.locations[li];
            if (loc < 0) {
                continue;
            }
            const uint32_t pos = static_cast<uint32_t>(loc) + 1;
            if (pos >= mask.reachable.size() || !mask.reachable[pos]) {
                const uint32_t r = static_cast<uint32_t>(loc) / cols;
                const uint32_t c = static_cast<uint32_t>(loc) % cols;
                const std::string msg =
                    "Task " + std::to_string(task.task_id) + " location["
                    + std::to_string(li) + "] at (r=" + std::to_string(r)
                    + ", c=" + std::to_string(c)
                    + ") is NOT in the largest physical component (at r="
                    + std::to_string(mask.row) + ", c=" + std::to_string(mask.col) + ", "
                    + std::to_string(mask.count) + " cells)";
                ASSERT(false, 201, msg);
            }
        }
    }
}

} // namespace straple
