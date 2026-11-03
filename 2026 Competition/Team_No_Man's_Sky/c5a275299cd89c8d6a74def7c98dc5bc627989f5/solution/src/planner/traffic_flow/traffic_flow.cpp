#include <planner/traffic_flow/traffic_flow.hpp>

#include <planner/traffic_flow/traffic_flow_series.hpp>
#include <environment/dynamic_heuristic_matrix.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/map.hpp>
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
#include <limits>
#include <iostream>
#include <memory>
#include <queue>
#include <vector>


namespace straple {

namespace {

// 4-связные смещения. Index = 0..3 совпадает с условной "EAST/SOUTH/WEST/NORTH"
// в дугах map, но здесь мы используем cell-уровень (без orientation), поэтому
// порядок несущественен — A* симметрично-инвариантен.
constexpr int32_t kDr[4] = {0, 1, 0, -1};
constexpr int32_t kDc[4] = {1, 0, -1, 0};

// Manhattan на физическом грид'е.
inline uint32_t manhattan_cells(uint32_t cols, uint32_t a, uint32_t b) {
    const int32_t ra = static_cast<int32_t>((a - 1) / cols);
    const int32_t ca = static_cast<int32_t>((a - 1) % cols);
    const int32_t rb = static_cast<int32_t>((b - 1) / cols);
    const int32_t cb = static_cast<int32_t>((b - 1) % cols);
    const int32_t dr = ra - rb;
    const int32_t dc = ca - cb;
    return static_cast<uint32_t>((dr < 0 ? -dr : dr) + (dc < 0 ? -dc : dc));
}

// Heuristic для A* в compute_one_path: точное (или близкое) расстояние от
// клетки `from_pos` до `target_pos` с учётом стен. Использует global HM
// (BlockPDB на iron, Precomputed на остальных). Берём min по 4 ориентациям
// from_pos — даёт direction-agnostic estimate. Если HM возвращает 0
// (cross-component на multi-component map) или kInvalidDist — fallback на
// Manhattan (надёжный admissible lower bound).
//
// На iron BlockPDB: O(1) lookup × 4 = O(1). На warehouse Precomputed: O(1).
// На картах без HM-row (Lazy с пустой строкой) HM вернёт fallback —
// тогда тоже используем Manhattan.
inline uint64_t tflow_heuristic(uint32_t from_pos, uint32_t target_pos) {
    const Map &map = get_map();
    const uint32_t cols = map.get_cols();
    const uint32_t manhattan = manhattan_cells(cols, from_pos, target_pos);
    if (!get_config().planner.epibt.tflow_use_hm_heuristic) {
        return manhattan;
    }
    const Graph &g = get_graph();
    const HeuristicMatrix &hm = get_hm();
    uint32_t best = HeuristicMatrix::kInvalidDist;
    for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
        const uint32_t node = g.get_node(Position(from_pos, dir));
        if (node == 0) {
            continue;
        }
        const uint32_t d = hm.get(node, target_pos);
        if (d != HeuristicMatrix::kInvalidDist && d < best) {
            best = d;
        }
    }
    if (best == HeuristicMatrix::kInvalidDist || best == 0u) {
        return manhattan;
    }
    return best > manhattan ? best : manhattan;
}

} // namespace

TrafficFlow &get_traffic_flow() {
    static TrafficFlow instance;
    return instance;
}

void TrafficFlow::reset() {
    paths_.clear();
    traffic_.clear();
    traffic_in_.clear();
    off_path_cache_.clear();
    tail_to_goal_.clear();
    last_targets_.clear();
    last_starts_.clear();
    presence_.clear();
    presence_kernel_dr_.clear();
    presence_kernel_dc_.clear();
    presence_kernel_w_.clear();
    presence_kernel_radius_ = 0;
    presence_kernel_falloff_ = -1.0;
    last_presence_tick_ = -1;
    last_rebuilt_tick_.clear();
    presence_scratch_.clear();
    use_presence_source_ = false;
    ready_ = false;
}

namespace {

// dir по смещению (dr, dc):
//   0=EAST (dr=0, dc=+1)
//   1=SOUTH (dr=+1, dc=0)
//   2=WEST (dr=0, dc=-1)
//   3=NORTH (dr=-1, dc=0)
inline uint32_t dir_from_cells(uint32_t cols, uint32_t from, uint32_t to) {
    const int32_t r_from = static_cast<int32_t>((from - 1) / cols);
    const int32_t c_from = static_cast<int32_t>((from - 1) % cols);
    const int32_t r_to = static_cast<int32_t>((to - 1) / cols);
    const int32_t c_to = static_cast<int32_t>((to - 1) % cols);
    const int32_t dr = r_to - r_from;
    const int32_t dc = c_to - c_from;
    if (dc == 1) return 0;
    if (dr == 1) return 1;
    if (dc == -1) return 2;
    if (dr == -1) return 3;
    return 0;  // same cell или диагональ (не должно случаться в walls-only path)
}

} // namespace

std::vector<uint32_t> TrafficFlow::compute_one_path(uint32_t start_pos,
                                                    uint32_t target_pos,
                                                    uint32_t prefix_size,
                                                    uint32_t congestion_weight,
                                                    uint32_t edge_congestion_weight,
                                                    TflowAStarScratch &scratch,
                                                    const std::vector<uint32_t> *own_path) {
    std::vector<uint32_t> path;
    if (start_pos == 0 || target_pos == 0 || start_pos == target_pos
        || prefix_size == 0) {
        if (start_pos != 0) {
            path.push_back(start_pos);
        }
        return path;
    }

    // Frank-Wolfe self-exclusion: own_count[cell] = сколько раз клетка в собственном
    // старом пути. При traffic-blend вычитаем — агент не избегает сам себя.
    scratch.own_count.clear();
    if (own_path != nullptr && traffic_weight_ > 0.0) {
        for (const uint32_t c : *own_path) {
            scratch.own_count[c]++;
        }
    }

    const Map &map = get_map();
    const uint32_t map_size = static_cast<uint32_t>(map.get_size());
    if (start_pos >= map_size || target_pos >= map_size) {
        return path;
    }
    if (!map.is_free(start_pos) || !map.is_free(target_pos)) {
        return path;
    }

    // GG-aware rotation-aware A*:
    //   state    = graph node (pos + orientation), nodes_size ≈ map_size × 4
    //   actions  = {FORWARD, ROTATE, COUNTER_ROTATE} (WAIT не используем —
    //              для шортест-пути по статичному графу он бесполезен)
    //   edge_cost(node, action) = graph.get_weight(node, action)  [GG-aware]
    //                           + congestion(target_pos_of(FORWARD), prev_dir)  [только для FW]
    //   heuristic(node, target_pos) = hm.get(node, target_pos)    [walls+rot+GG aware]
    //
    // GG-флоу: graph.get_weight для FORWARD-действий по направлению GG ниже,
    // чем против → A* предпочитает GG-направления, в полной аналогии с тем,
    // как get_smart_dist_IMPL делает приоритеты operations. Congestion вкладывается
    // поверх как добавка: cells с большим traffic_ имеют больший combined
    // cost → TFLOW путь огибает congested cells, но без выхода из GG-flow.
    const Graph &g = get_graph();
    const HeuristicMatrix &hm = get_hm();
    const uint32_t nodes_size = g.get_nodes_size();

    // Источник эвристики/дистанции к target: DHM (congestion-aware, если включён
    // и строка готова) с fallback на HM. Берём строку DHM ОДИН раз на путь —
    // дальше row_dist(*dhm_row, node) lock-free. DHM inadmissible → A* находит
    // congestion-смещённый (не строго кратчайший) путь, что для guide желательно.
    std::shared_ptr<const DynamicHeuristicMatrix::Row> dhm_row;
    if (use_dhm_source_ && get_dynamic_hm().ready()) {
        dhm_row = get_dynamic_hm().get_row(target_pos);
    }

    // Thread_local scratch с generation-based reset (этот метод вызывается
    // single-thread'ом в compute()). Размер по nodes_size, не map_size.
    //   cell_len[node] = число FORWARD-шагов от start до node (т.е. число
    //   cells пути ОТ start, не считая саму start-cell). Reconstructed путь
    //   для node с cell_len == k содержит ровно k+1 cells. Это НЕ g_score
    //   (тот — взвешенная GG+congestion стоимость), а чистая длина-в-клетках,
    //   нужная чтобы оборвать A* ровно на prefix_size клетках.
    std::vector<uint32_t> &g_score = scratch.g_score;
    std::vector<uint32_t> &cell_len = scratch.cell_len;
    std::vector<uint32_t> &came_from_node = scratch.came_from_node;
    std::vector<uint8_t> &came_from_action = scratch.came_from_action;
    std::vector<uint32_t> &closed_gen = scratch.closed_gen;
    uint32_t &cur_gen = scratch.cur_gen;
    if (g_score.size() != nodes_size) {
        g_score.assign(nodes_size, 0u);
        cell_len.assign(nodes_size, 0u);
        came_from_node.assign(nodes_size, 0u);
        came_from_action.assign(nodes_size, 0u);
        closed_gen.assign(nodes_size, 0u);
        cur_gen = 0;
    }
    cur_gen++;
    if (cur_gen == 0u) {
        std::fill(closed_gen.begin(), closed_gen.end(), 0u);
        cur_gen = 1u;
    }

    auto node_heuristic = [&](uint32_t node) -> uint32_t {
        if (dhm_row) {
            const uint32_t hd = DynamicHeuristicMatrix::row_dist(*dhm_row, node);
            if (hd != HeuristicMatrix::kInvalidDist) {
                return hd;
            }
        }
        const uint32_t h = hm.get(node, target_pos);
        if (h == HeuristicMatrix::kInvalidDist) {
            return std::numeric_limits<uint32_t>::max();
        }
        return h;
    };

    using PQEntry = std::pair<uint64_t, uint32_t>;  // (f_score, node)
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;

    // Стартуем со всех 4 ориентаций start_pos — A* выберет ту, что даёт
    // минимальный cost (фактически это эквивалентно стартовому "виртуальному
    // выбору" orientation: agent в свободной cell может за W-action ничего не
    // тратить, рассматриваем минимум по 4 dirs).
    uint32_t found_target_node = 0;
    uint64_t best_target_f = std::numeric_limits<uint64_t>::max();
    for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
        const uint32_t start_node = g.get_node(Position(start_pos, dir));
        if (start_node == 0u || start_node >= nodes_size) {
            continue;
        }
        g_score[start_node] = 0;
        cell_len[start_node] = 0;
        came_from_node[start_node] = 0;
        came_from_action[start_node] = 0;
        closed_gen[start_node] = cur_gen;
        const uint32_t h = node_heuristic(start_node);
        if (h == std::numeric_limits<uint32_t>::max()) {
            continue;
        }
        open.emplace(h, start_node);
    }

    // expand_cap теперь лишь safety-net, а не первичная граница: A* обрывается
    // по prefix-distance (см. термин по cell_len ниже), т.е. после ~prefix_size
    // клеток продвижения к goal, а не после полного 200-500-клеточного пути.
    // Ожидаемое число expand'ов ~ O(prefix_size × branching) (десятки-сотни на
    // prefix=50), а не O(full-path × branching). Cap держим пропорционально
    // prefix_size с большим запасом — он срабатывает только в патологии
    // (узкий лабиринт, где обход prefix-окна требует много backtrack'а).
    const uint32_t expand_cap = std::max<uint32_t>(prefix_size * 64u, 4096u);
    uint32_t expanded = 0;

    constexpr uint32_t kFwAction = 0;  // ActionType::FORWARD
    constexpr uint32_t kCrAction = 1;  // ActionType::ROTATE
    constexpr uint32_t kCcrAction = 2; // ActionType::COUNTER_ROTATE

    // Prefix-cap: guide'у нужны лишь первые prefix_size клеток к goal'у. Узел с
    // cell_len == k реконструирует путь из k+1 клеток, значит для пути ровно в
    // prefix_size клеток достаточно cell_len == prefix_size - 1. Когда мы
    // POP'аем такой узел, он (извлекаясь в f-порядке с почти точной HM)
    // лежит на near-оптимальном маршруте к goal'у → обрываем поиск и берём его
    // как конец префикса. prefix_size >= 1 гарантирован ранним return выше.
    const uint32_t prefix_cell_len = prefix_size - 1u;

    while (!open.empty()) {
        const auto [f, node] = open.top();
        open.pop();
        const Position p = g.get_pos(node);
        if (p.get_pos() == target_pos) {
            if (f < best_target_f) {
                best_target_f = f;
                found_target_node = node;
            }
            break;  // первое извлечение из PQ — оптимальный (A* invariant)
        }
        const uint32_t cur_g = g_score[node];
        const uint32_t cur_h = node_heuristic(node);
        if (cur_h == std::numeric_limits<uint32_t>::max() || f != cur_g + cur_h) {
            continue;  // stale entry
        }
        // Достигли prefix-дистанции (goal дальше префикса): этот узел —
        // конец искомого префикса. Реконструируем путь именно до него.
        if (cell_len[node] >= prefix_cell_len) {
            found_target_node = node;
            break;
        }

        expanded++;
        if (expanded > expand_cap) {
            break;
        }

        const uint32_t actions[3] = {kFwAction, kCrAction, kCcrAction};
        for (uint32_t action : actions) {
            const uint32_t next_node = g.get_to_node(node, action);
            if (next_node == 0u || next_node >= nodes_size) {
                continue;
            }
            const uint32_t base_cost = g.get_weight(node, action);
            if (base_cost == 0u && !use_presence_source_) {
                continue;  // best-response: стена / GG-no-edge заблокированы
            }
            // Presence-guide: стоимость ребра = 1 ХОД (согласовано с HM-эвристикой,
            // которая в клетках-ходах), а НЕ GG-взвешенная get_weight. Иначе A*
            // минимизирует GG-поток (единицы ≠ HM) и русло уходит ОТ цели по течению
            // GG вместо кратчайшего к цели. Стены отсечены next_node==0 выше;
            // GG-forbidden физические рёбра (base_cost==0) в presence разрешаем ценой 1.
            uint32_t edge_cost = use_presence_source_ ? 1u : base_cost;

            // Congestion penalty только для FORWARD (rotation/wait не меняют cell).
            if (action == kFwAction) {
                const Position np = g.get_pos(next_node);
                const uint32_t npos = np.get_pos();
                const uint32_t prev_dir = p.get_dir();  // направление при въезде в npos
                if (use_presence_source_) {
                    // A* с 3 полями (AgentField=presence / BadField=bad / TrafficField=
                    // traffic): edge += round(Σ wᵢ·Fieldᵢ[npos]). Огибает текущие
                    // скопления, исторически-плохие зоны и загруженные guide-пути.
                    double field_cost = 0.0;
                    if (npos < presence_.size()) {
                        field_cost += presence_weight_ * static_cast<double>(presence_[npos]);
                    }
                    if (bad_weight_ > 0.0 && npos < bad_.size()) {
                        field_cost += bad_weight_ * static_cast<double>(bad_[npos]);
                    }
                    if (traffic_weight_ > 0.0 && npos < traffic_.size()) {
                        // Self-exclusion: вычесть собственный старый путь (агент не
                        // избегает себя). own_count пуст → без вычитания.
                        uint32_t traffic_val = traffic_[npos];
                        if (!scratch.own_count.empty()) {
                            const auto it = scratch.own_count.find(npos);
                            if (it != scratch.own_count.end()) {
                                traffic_val = traffic_val > it->second
                                                      ? traffic_val - it->second
                                                      : 0u;
                            }
                        }
                        field_cost += traffic_weight_ * static_cast<double>(traffic_val);
                    }
                    edge_cost += static_cast<uint32_t>(std::lround(field_cost));
                } else if (get_config().planner.epibt.tflow_multiplicative_cost) {
                    const uint32_t opp_dir = (prev_dir + 2u) & 3u;
                    const uint32_t out_from_curr =
                            traffic_in_[static_cast<size_t>(p.get_pos()) * 4u + prev_dir];
                    const uint32_t into_next_opp =
                            traffic_in_[static_cast<size_t>(npos) * 4u + opp_dir];
                    uint32_t vertex_flow = 0;
                    for (uint32_t dd = 0; dd < 4; dd++) {
                        vertex_flow += traffic_in_[
                                static_cast<size_t>(npos) * 4u + dd];
                    }
                    edge_cost += (out_from_curr + 1u) * into_next_opp
                                 + vertex_flow / 2u;
                } else {
                    edge_cost += congestion_weight * traffic_[npos];
                    if (edge_congestion_weight != 0u) {
                        const uint32_t opp_dir = (prev_dir + 2u) & 3u;
                        edge_cost += edge_congestion_weight
                                     * traffic_in_[
                                             static_cast<size_t>(npos) * 4u + opp_dir];
                    }
                }
            }

            const uint32_t tentative_g = cur_g + edge_cost;
            if (closed_gen[next_node] == cur_gen && tentative_g >= g_score[next_node]) {
                continue;
            }
            const uint32_t h = node_heuristic(next_node);
            if (h == std::numeric_limits<uint32_t>::max()) {
                continue;
            }
            g_score[next_node] = tentative_g;
            cell_len[next_node] = cell_len[node] + (action == kFwAction ? 1u : 0u);
            came_from_node[next_node] = node;
            came_from_action[next_node] = static_cast<uint8_t>(action);
            closed_gen[next_node] = cur_gen;
            open.emplace(static_cast<uint64_t>(tentative_g) + h, next_node);
        }
    }

    if (found_target_node == 0u) {
        return path;
    }

    // Reconstruct path backwards: собираем последовательность cells. Rotation
    // actions не меняют cell, поэтому добавляем cell только когда action ==
    // FORWARD (или это start). Идём backwards от target_node до start_node.
    std::vector<uint32_t> reversed;
    reversed.reserve(prefix_size + 1u);
    uint32_t cur = found_target_node;
    reversed.push_back(g.get_pos(cur).get_pos());
    while (came_from_node[cur] != 0u) {
        const uint32_t action = came_from_action[cur];
        const uint32_t prev = came_from_node[cur];
        if (action == kFwAction) {
            // FW changed cell — добавляем cell прежнего node (prev).
            reversed.push_back(g.get_pos(prev).get_pos());
        }
        // rotation: cell не сменился, не добавляем.
        cur = prev;
    }
    if (reversed.empty() || reversed.back() != start_pos) {
        return {};
    }
    std::reverse(reversed.begin(), reversed.end());
    if (reversed.size() > prefix_size) {
        reversed.resize(prefix_size);
    }
    return reversed;
}

void TrafficFlow::compute(const std::vector<uint32_t> &start_cells,
                          const std::vector<uint32_t> &target_cells,
                          uint32_t prefix_size,
                          uint32_t iter_multiplier,
                          uint32_t congestion_weight,
                          uint32_t edge_congestion_weight,
                          TimePoint deadline,
                          bool use_dhm,
                          int tick) {
    ASSERT(start_cells.size() == target_cells.size(), 250,
           "TrafficFlow::compute start/target size mismatch");
    use_dhm_source_ = use_dhm;

    // Presence-heatmap источник congestion: отдельная ветка, обходит iterated
    // best-response (traffic_ не поддерживается). Default-off → прежнее поведение.
    const auto &cfg_presence = get_config().planner.epibt;
    if (cfg_presence.tflow_presence) {
        use_presence_source_ = true;
        presence_weight_ = cfg_presence.tflow_presence_weight;
        traffic_weight_ = cfg_presence.tflow_traffic_weight;
        bad_weight_ = cfg_presence.tflow_bad ? cfg_presence.tflow_bad_weight : 0.0;
        update_presence(start_cells, tick, cfg_presence.tflow_presence_radius,
                        cfg_presence.tflow_presence_falloff,
                        cfg_presence.tflow_presence_deposit,
                        cfg_presence.tflow_presence_decay);
        // BadField deposit: агенты, НЕ ПРИБЛИЗИВШИЕСЯ к цели с прошлого цикла —
        // HM-dist(now,target) >= HM-dist(prev,target). Ловит стоял (WAIT), крутился
        // на месте и «обходил» (двигался, но dist не упал). last_starts_ = позиции
        // прошлого compute; HM walls-aware.
        if (cfg_presence.tflow_bad) {
            std::vector<uint32_t> bad_cells;
            const uint32_t bad_n = static_cast<uint32_t>(start_cells.size());
            const HeuristicMatrix &hm = get_hm();
            const Graph &g = get_graph();
            for (uint32_t a = 0; a < bad_n; a++) {
                if (a >= last_starts_.size() || start_cells[a] == 0u
                    || target_cells[a] == 0u) {
                    continue;
                }
                // Прогресс сравним ТОЛЬКО если цель не менялась с прошлого цикла:
                // иначе d_prev считается от старой позиции к НОВОЙ цели → хороший ход
                // ложно помечается «плохим». Смена цели → пропускаем (не bad).
                if (a >= last_targets_.size() || last_targets_[a] != target_cells[a]) {
                    continue;
                }
                const uint32_t prev = last_starts_[a];
                if (prev == 0u) {
                    continue;
                }
                const uint32_t cur_node = g.get_node(Position(start_cells[a], 0));
                const uint32_t prev_node = g.get_node(Position(prev, 0));
                if (cur_node == 0u || prev_node == 0u) {
                    continue;
                }
                const uint32_t d_cur = hm.get(cur_node, target_cells[a]);
                const uint32_t d_prev = hm.get(prev_node, target_cells[a]);
                if (d_cur != HeuristicMatrix::kInvalidDist
                    && d_prev != HeuristicMatrix::kInvalidDist && d_cur >= d_prev) {
                    bad_cells.push_back(start_cells[a]);
                }
            }
            update_bad(bad_cells, tick, cfg_presence.tflow_bad_radius,
                       cfg_presence.tflow_bad_falloff, cfg_presence.tflow_bad_deposit,
                       cfg_presence.tflow_bad_decay);
        }
        compute_presence(start_cells, target_cells, prefix_size,
                         cfg_presence.tflow_presence_weight, deadline, tick);
        return;
    }
    use_presence_source_ = false;

    const uint32_t N = static_cast<uint32_t>(start_cells.size());
    const uint32_t effective_prefix = (prefix_size == 0) ? 50u : prefix_size;
    const Map &map = get_map();
    const uint32_t map_size = static_cast<uint32_t>(map.get_size());
    const uint32_t map_cols = map.get_cols();

    // INVARIANT: traffic_/traffic_in_ == сумма по всем текущим paths_. Путь
    // лежит в traffic_ тогда и только тогда, когда он является текущим paths_[r].
    // add/remove поддерживают этот инвариант; incremental remove-then-add для
    // dirty-агентов не трогает вклад clean-агентов → инвариант сохраняется.
    auto add_path_to_traffic = [&](const std::vector<uint32_t> &p) {
        for (size_t i = 0; i < p.size(); i++) {
            const uint32_t pos = p[i];
            ASSERT(pos < traffic_.size(), 251, "TrafficFlow traffic_ OOB");
            traffic_[pos]++;
            if (i > 0) {
                const uint32_t dir = dir_from_cells(map_cols, p[i - 1], pos);
                traffic_in_[static_cast<size_t>(pos) * 4u + dir]++;
            }
        }
    };

    auto remove_path_from_traffic = [&](const std::vector<uint32_t> &p) {
        for (size_t i = 0; i < p.size(); i++) {
            const uint32_t pos = p[i];
            ASSERT(traffic_[pos] > 0, 252, "TrafficFlow traffic_ underflow");
            traffic_[pos]--;
            if (i > 0) {
                const uint32_t dir = dir_from_cells(map_cols, p[i - 1], pos);
                const size_t k = static_cast<size_t>(pos) * 4u + dir;
                ASSERT(traffic_in_[k] > 0, 253, "TrafficFlow traffic_in_ underflow");
                traffic_in_[k]--;
            }
        }
    };

    const Graph &g = get_graph();
    const HeuristicMatrix &hm = get_hm();

    // tail_to_goal_[r] = min over dir of HM(node(path.back, dir), target).
    // Single-threaded запись здесь, потом read-only в get_dist_via_path
    // (thread-safe для PMSEPIBTX_LNS portfolio).
    auto recompute_tail = [&](uint32_t r) {
        const auto &p = paths_[r];
        if (p.empty() || target_cells[r] == 0u) {
            tail_to_goal_[r] = HeuristicMatrix::kInvalidDist;
            return;
        }
        uint32_t best_tail = HeuristicMatrix::kInvalidDist;
        const uint32_t back_pos = p.back();
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            const uint32_t node = g.get_node(Position(back_pos, dir));
            if (node == 0u) {
                continue;
            }
            const uint32_t v = hm.get(node, target_cells[r]);
            if (v != HeuristicMatrix::kInvalidDist && v < best_tail) {
                best_tail = v;
            }
        }
        tail_to_goal_[r] = best_tail;
    };

    // Полная переинициализация требуется, если число агентов изменилось
    // (или это первый вызов после reset() — тогда last_targets_ пустой и его
    // размер != N), а также если внутренние буферы рассинхронизированы.
    const bool full_reset = (last_targets_.size() != static_cast<size_t>(N))
                            || (last_starts_.size() != static_cast<size_t>(N))
                            || (paths_.size() != static_cast<size_t>(N))
                            || (tail_to_goal_.size() != static_cast<size_t>(N))
                            || (traffic_.size() != static_cast<size_t>(map_size));

    // Кэш off-path инвалидируется при любом изменении paths_ (он keyed по
    // end_cell и шарится между агентами); пересчитывается лениво в
    // get_off_path_penalty. Чистим всегда — дёшево и корректно.
    off_path_cache_.assign(N, {});

    const auto t0 = std::chrono::steady_clock::now();

    if (full_reset) {
        // ---- FULL RESET: перестраиваем все пути с нуля (как раньше). ----
        paths_.assign(N, {});
        traffic_.assign(map_size, 0u);
        traffic_in_.assign(static_cast<size_t>(map_size) * 4u, 0u);
        tail_to_goal_.assign(N, HeuristicMatrix::kInvalidDist);

        // Phase 1: initial AON paths (congestion=0). Baseline без учёта
        // других агентов; после всех init traffic_ собирает overlap.
        for (uint32_t r = 0; r < N; r++) {
            if (start_cells[r] == 0 || target_cells[r] == 0) {
                continue;
            }
            paths_[r] = compute_one_path(start_cells[r], target_cells[r],
                                         effective_prefix, 0u, 0u, br_scratch_);
            add_path_to_traffic(paths_[r]);
            if (std::chrono::steady_clock::now() >= deadline) {
                DEBUG_LOG("[TFLOW] init AON timed out after ", r, "/", N,
                          " agents — using partial paths");
                // Частичный init: оставшиеся paths_[r] пустые → они dirty на
                // следующем boundary'е (incremental доберёт). tail для
                // построенных уже валиден? нет — пересчитаем ниже на тех, что
                // непустые; для пустых — kInvalidDist (default).
                for (uint32_t rr = 0; rr <= r && rr < N; rr++) {
                    recompute_tail(rr);
                }
                last_targets_ = target_cells;
                last_starts_ = start_cells;
                ready_ = true;
                return;
            }
        }

        const auto t_init = std::chrono::steady_clock::now();
        const double init_sec =
                std::chrono::duration<double>(t_init - t0).count();

        // Phase 2: iterated best-response. Round-robin update.
        const uint64_t target_iters = static_cast<uint64_t>(N)
                                      * static_cast<uint64_t>(iter_multiplier);
        uint64_t accepted_changes = 0;
        uint64_t iter = 0;
        for (; iter < target_iters; iter++) {
            const uint32_t r = static_cast<uint32_t>(iter % N);
            if (start_cells[r] == 0 || target_cells[r] == 0) {
                continue;
            }

            remove_path_from_traffic(paths_[r]);

            std::vector<uint32_t> new_path = compute_one_path(
                    start_cells[r], target_cells[r],
                    effective_prefix, congestion_weight,
                    edge_congestion_weight, br_scratch_);

            if (new_path.empty()) {
                new_path = paths_[r];  // keep old
            }
            if (new_path != paths_[r]) {
                accepted_changes++;
            }

            add_path_to_traffic(new_path);
            paths_[r] = std::move(new_path);

            if ((iter & 0x1Fu) == 0u
                && std::chrono::steady_clock::now() >= deadline) {
                break;
            }
        }
        for (uint32_t r = 0; r < N; r++) {
            recompute_tail(r);
        }

        last_targets_ = target_cells;
        last_starts_ = start_cells;
        ready_ = true;
        const double total_sec = std::chrono::duration<double>(
                                         std::chrono::steady_clock::now() - t0)
                                         .count();
        DEBUG_LOG("[TFLOW] compute done (full): agents=", N,
                  ", prefix=", effective_prefix,
                  ", multiplier=", iter_multiplier,
                  ", cw=", congestion_weight,
                  " | init AON: ", init_sec, "s",
                  " | iters: ", iter, "/", target_iters,
                  " (accepted ", accepted_changes, ")",
                  " | total ", total_sec, "s");
        return;
    }

    // ---- INCREMENTAL: перестраиваем только dirty-агентов. ----
    // paths_/traffic_/traffic_in_/tail_to_goal_ персистят с прошлого вызова.

    // dirty[r] = true, если путь агента надо перестроить. GOAL-ONLY условие:
    //   * target сменился (goal moved) — target_cells[r] != last_targets_[r],
    //   * нет кэшированного пути (paths_[r] пуст — не построен / failed),
    //   * target == 0 (агент disabled → его путь надо снять с traffic_).
    //
    // DRIFT НЕ делает агента dirty. Раньше start_off_prefix() помечал dirty
    // каждого агента, чей start ушёл за пределы кэшированного префикса; на
    // warehouse при слабом guide-bias EPIBTX это держало dirty ~4700/5000
    // каждый boundary → guide никогда не наполнялся и compute() таймаутил.
    // Теперь построенный агент СОХРАНЯЕТ guide-путь даже соскользнув с него:
    // get_dist_via_path сканирует весь путь в поисках клетки, ближайшей к
    // запрошенному end_node (он толерантен к тому, что agent не на старте
    // пути). Если агент дрейфанул за пределы префикса, get_dist_via_path
    // вернёт kInvalidDist → EPIBTX gracefully падает на baseline-HM для этого
    // агента (приемлемая деградация, несравнимо дешевле, чем re-A* 4700
    // агентов на каждом boundary). Путь освежается, когда у агента в
    // следующий раз сменится goal. Итог: boundary 1 — все dirty (пути пусты)
    // → строим сколько влезает (теперь дёшево) → поле наполняется за
    // несколько boundary'ев; дальше steady-state dirty = только goal-changes.
    //
    // ВАЖНО: last_targets_/last_starts_ коммитим ПОАГЕНТНО (не bulk в конце).
    // Для un-rebuilt dirty-агента (timed-out) мы НЕ обновляем last_targets_[r] —
    // иначе goal_changed станет false на след. boundary'е и агент мог бы
    // остаться со stale-путём на старый goal (если start всё ещё на старом
    // префиксе). Оставляя старый last_targets_[r], гарантируем повторный rebuild.
    uint32_t dirty_total = 0;
    uint32_t disabled_cleared = 0;
    std::vector<uint32_t> dirty_agents;
    dirty_agents.reserve(N);
    for (uint32_t r = 0; r < N; r++) {
        if (target_cells[r] == 0u) {
            // Disabled / on-target: снять прошлый путь с traffic_, очистить.
            if (!paths_[r].empty()) {
                remove_path_from_traffic(paths_[r]);
                paths_[r].clear();
                disabled_cleared++;
            }
            tail_to_goal_[r] = HeuristicMatrix::kInvalidDist;
            last_targets_[r] = target_cells[r];  // обработан (== 0)
            last_starts_[r] = start_cells[r];
            continue;
        }
        if (start_cells[r] == 0u) {
            // Нет позиции, но target есть (редкий случай) — не трогаем путь,
            // коммитим target чтобы не зацикливать как dirty.
            last_targets_[r] = target_cells[r];
            last_starts_[r] = start_cells[r];
            continue;
        }
        const bool goal_changed = (target_cells[r] != last_targets_[r]);
        const bool no_path = paths_[r].empty();
        if (goal_changed || no_path) {
            dirty_agents.push_back(r);
        } else {
            // Clean: путь и его вклад в traffic_ остаются (даже если агент
            // дрейфанул с него). last_starts_ коммитим для симметрии; drift НЕ
            // триггерит rebuild (значение пока не читается), target не менялся.
            last_starts_[r] = start_cells[r];
        }
    }
    dirty_total = static_cast<uint32_t>(dirty_agents.size());

    // Rebuild dirty-агентов против ПЕРСИСТЕНТНОГО (текущего) traffic_.
    // remove old → compute против traffic_ без своего старого пути → add new.
    // Это конгешн-aware: clean-агенты уже сидят в traffic_, dirty обходит их.
    uint32_t rebuilt = 0;
    bool timed_out = false;
    for (uint32_t idx = 0; idx < dirty_agents.size(); idx++) {
        const uint32_t r = dirty_agents[idx];
        remove_path_from_traffic(paths_[r]);

        std::vector<uint32_t> new_path = compute_one_path(
                start_cells[r], target_cells[r],
                effective_prefix, congestion_weight,
                edge_congestion_weight, br_scratch_);

        if (new_path.empty()) {
            // Unreachable / no path — оставляем пустой. Поскольку last_targets_[r]
            // ниже коммитим на текущий target, на следующем boundary'е goal_changed
            // будет false, но no_path (paths_[r].empty()) снова пометит агента
            // dirty → повторный rebuild. traffic_ при этом без его вклада — ок,
            // инвариант "path в traffic_ iff он текущий paths_[r]" соблюдён.
            paths_[r].clear();
        } else {
            paths_[r] = std::move(new_path);
        }
        add_path_to_traffic(paths_[r]);
        recompute_tail(r);
        // Коммитим состояние ТОЛЬКО для фактически перестроенных агентов.
        last_targets_[r] = target_cells[r];
        last_starts_[r] = start_cells[r];
        rebuilt++;

        if ((idx & 0x0Fu) == 0u
            && std::chrono::steady_clock::now() >= deadline) {
            // Оставшиеся dirty-агенты НЕ обработаны: их last_targets_[r] остаётся
            // старым → goal_changed снова true (либо путь пуст) → rebuild на
            // следующем boundary'е. traffic_ консистентен: для каждого уже
            // обработанного агента remove+add отработали парно.
            timed_out = true;
            break;
        }
    }

    ready_ = true;
    const double total_sec = std::chrono::duration<double>(
                                     std::chrono::steady_clock::now() - t0)
                                     .count();
    DEBUG_LOG("[TFLOW] compute done (incr): agents=", N,
              ", prefix=", effective_prefix,
              ", cw=", congestion_weight,
              " | dirty: ", dirty_total,
              " rebuilt: ", rebuilt,
              " disabled_cleared: ", disabled_cleared,
              (timed_out ? " (TIMED OUT)" : ""),
              " | total ", total_sec, "s");
}

const std::vector<uint32_t> &TrafficFlow::get_path(uint32_t r) const {
    static const std::vector<uint32_t> empty;
    if (r >= paths_.size()) {
        return empty;
    }
    return paths_[r];
}

uint32_t TrafficFlow::get_off_path_penalty(uint32_t r,
                                            uint32_t end_cell,
                                            uint32_t lookahead_cells,
                                            uint32_t cap) const {
    if (r >= paths_.size() || cap == 0) {
        return 0;
    }
    const auto &p = paths_[r];
    if (p.empty()) {
        return 0;  // нет path — не штрафуем
    }
    // Кэш: возвращаем сохранённое значение если уже считали для этой end_cell.
    // Очищается в compute() после каждого пересчёта путей.
    if (r < off_path_cache_.size()) {
        auto &cache = off_path_cache_[r];
        const auto it = cache.find(end_cell);
        if (it != cache.end()) {
            return it->second;
        }
    }

    // HM-distance до nearest cell of paths_[r] в окне lookahead. HM
    // (BlockPDB на iron, Precomputed на остальных) даёт точную walls-aware
    // distance — в отличие от Manhattan, который через стены underestimate'ит.
    const Graph &g = get_graph();
    const HeuristicMatrix &hm = get_hm();
    const uint32_t end_node = g.get_node(Position(end_cell, 0));
    uint32_t best = cap;
    if (end_node != 0) {
        const uint32_t scan_len = std::min<uint32_t>(
                lookahead_cells, static_cast<uint32_t>(p.size()));
        for (uint32_t i = 0; i < scan_len; i++) {
            const uint32_t d = hm.get(end_node, p[i]);
            if (d == HeuristicMatrix::kInvalidDist) {
                continue;  // unreachable от end_node до этой path cell — skip
            }
            if (d < best) {
                best = d;
                if (best == 0) {
                    break;
                }
            }
        }
    }
    if (r < off_path_cache_.size()) {
        off_path_cache_[r][end_cell] = best;
    }
    return best;
}

int32_t TrafficFlow::get_alignment_score(uint32_t r,
                                          uint32_t op_start_cell,
                                          const std::vector<uint32_t> &op_cells,
                                          uint32_t lookahead_cells) const {
    if (r >= paths_.size() || op_cells.empty()) {
        return 0;
    }
    const auto &p = paths_[r];
    if (p.empty()) {
        return 0;
    }
    const uint32_t scan_len = std::min<uint32_t>(
            lookahead_cells, static_cast<uint32_t>(p.size()));

    // Найти s_idx: первое occurrence op_start_cell в окне prefix.
    int32_t s_idx = -1;
    for (uint32_t i = 0; i < scan_len; i++) {
        if (p[i] == op_start_cell) {
            s_idx = static_cast<int32_t>(i);
            break;
        }
    }
    if (s_idx < 0) {
        return 0;  // agent off-path → no bonus
    }

    // Walk op_cells; ROTATE/WAIT не двигают (op_cells[d] == prev_cell) — skip.
    // На каждом forward-шаге сравнить с paths_[r][s_idx + 1 + score].
    int32_t score = 0;
    uint32_t prev_cell = op_start_cell;
    int32_t cursor = s_idx;
    for (uint32_t d = 0; d < op_cells.size(); d++) {
        if (op_cells[d] == prev_cell) {
            continue;  // rotation or wait on the same cell
        }
        cursor++;
        if (cursor >= static_cast<int32_t>(scan_len)) {
            break;  // прошли prefix
        }
        if (p[cursor] == op_cells[d]) {
            score++;
            prev_cell = op_cells[d];
        } else {
            break;  // op deviated
        }
    }
    return score;
}

uint32_t TrafficFlow::get_dist_via_path(uint32_t r,
                                         uint32_t end_node,
                                         uint32_t target_pos) const {
    // Pure-функция: const-read paths_[r] и tail_to_goal_[r] (pre-computed
    // в compute() single-threaded). HM.get() сам thread-safe. Никаких
    // мутаций — безопасно для concurrent чтения из PMSEPIBTX_LNS-портфеля.
    if (r >= paths_.size() || r >= tail_to_goal_.size()) {
        return HeuristicMatrix::kInvalidDist;
    }
    // FIX (iron-коллапс): путь paths_[r] + tail_to_goal_[r] построены для
    // last_targets_[r]. Если текущая цель сменилась (target_pos != last_targets_[r]) —
    // путь УСТАРЕЛ (ведёт к СТАРОЙ цели). Использовать его = гнать агента не туда →
    // WAIT-коллапс, когда compute() не успевает перестроить (iron 10k: 9934 dirty /
    // 17 rebuilt → planned_wait 0.978 → 684 задач). Возвращаем invalid → планер
    // откатывается на HM (текущая цель). Свежие пути (goal не менялся) работают как прежде.
    if (r >= last_targets_.size() || last_targets_[r] != target_pos) {
        return HeuristicMatrix::kInvalidDist;
    }
    const auto &p = paths_[r];
    if (p.empty()) {
        return HeuristicMatrix::kInvalidDist;
    }
    const uint32_t tail = tail_to_goal_[r];
    if (tail == HeuristicMatrix::kInvalidDist) {
        return HeuristicMatrix::kInvalidDist;
    }

    const HeuristicMatrix &hm = get_hm();
    uint32_t best = HeuristicMatrix::kInvalidDist;
    const uint32_t len = static_cast<uint32_t>(p.size());
    for (uint32_t i = 0; i < len; i++) {
        const uint32_t d = hm.get(end_node, p[i]);
        if (d == HeuristicMatrix::kInvalidDist) {
            continue;
        }
        const uint32_t cost = d + (len - 1u - i) + tail;
        if (cost < best) {
            best = cost;
        }
    }
    return best;
}

void TrafficFlow::update_presence(const std::vector<uint32_t> &start_cells, int tick,
                                  uint32_t radius, double falloff, double deposit,
                                  double decay) {
    const Map &map = get_map();
    const uint32_t map_size = static_cast<uint32_t>(map.get_size());
    const int32_t cols = static_cast<int32_t>(map.get_cols());
    if (cols <= 0 || map_size == 0u) {
        return;
    }
    const int32_t rows = static_cast<int32_t>((map_size - 1u) / static_cast<uint32_t>(cols));
    if (presence_.size() != map_size) {
        presence_.assign(map_size, 0.0f);
        last_presence_tick_ = -1;
    }
    // Stamp-gate: поле обновляется ровно раз на реальный тик (честное ×decay).
    // tick < 0 → без гейта (обновление на каждый вызов).
    if (tick >= 0 && tick == last_presence_tick_) {
        return;
    }

    // Затухание всего поля.
    const float d = static_cast<float>(decay);
    if (d <= 0.0f) {
        std::fill(presence_.begin(), presence_.end(), 0.0f);
    } else if (d < 1.0f) {
        for (float &v : presence_) {
            v *= d;
        }
    }

    // Ленивая пересборка diamond-ядра разлёта: offset (dr,dc) + вес кольца falloff^ring.
    if (radius != presence_kernel_radius_ || falloff != presence_kernel_falloff_) {
        presence_kernel_dr_.clear();
        presence_kernel_dc_.clear();
        presence_kernel_w_.clear();
        const int32_t rad = static_cast<int32_t>(radius);
        const float fo = static_cast<float>(falloff);
        for (int32_t dr = -rad; dr <= rad; dr++) {
            for (int32_t dc = -rad; dc <= rad; dc++) {
                const int32_t ring = (dr < 0 ? -dr : dr) + (dc < 0 ? -dc : dc);
                if (ring > rad) {
                    continue;
                }
                float w = 1.0f;
                for (int32_t k = 0; k < ring; k++) {
                    w *= fo;
                }
                presence_kernel_dr_.push_back(dr);
                presence_kernel_dc_.push_back(dc);
                presence_kernel_w_.push_back(w);
            }
        }
        presence_kernel_radius_ = radius;
        presence_kernel_falloff_ = falloff;
    }

    // Deposit: каждый агент добавляет присутствие в diamond вокруг своей клетки.
    const float dep = static_cast<float>(deposit);
    const size_t kernel_size = presence_kernel_w_.size();
    for (const uint32_t cell : start_cells) {
        if (cell == 0u || cell >= map_size) {
            continue;
        }
        const int32_t loc0 = static_cast<int32_t>(cell) - 1;
        const int32_t row = loc0 / cols;
        const int32_t col = loc0 % cols;
        for (size_t k = 0; k < kernel_size; k++) {
            const int32_t nr = row + presence_kernel_dr_[k];
            const int32_t nc = col + presence_kernel_dc_[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) {
                continue;
            }
            const uint32_t ncell =
                    static_cast<uint32_t>(nr * cols + nc) + 1u;
            if (ncell < map_size && map.is_free(ncell)) {
                presence_[ncell] += dep * presence_kernel_w_[k];
            }
        }
    }
    last_presence_tick_ = tick;
}

void TrafficFlow::update_bad(const std::vector<uint32_t> &bad_cells, int tick,
                             uint32_t radius, double falloff, double deposit,
                             double decay) {
    const Map &map = get_map();
    const uint32_t map_size = static_cast<uint32_t>(map.get_size());
    const int32_t cols = static_cast<int32_t>(map.get_cols());
    if (cols <= 0 || map_size == 0u) {
        return;
    }
    const int32_t rows = static_cast<int32_t>((map_size - 1u) / static_cast<uint32_t>(cols));
    if (bad_.size() != map_size) {
        bad_.assign(map_size, 0.0f);
        last_bad_tick_ = -1;
    }
    if (tick >= 0 && tick == last_bad_tick_) {
        return;
    }
    const float d = static_cast<float>(decay);
    if (d <= 0.0f) {
        std::fill(bad_.begin(), bad_.end(), 0.0f);
    } else if (d < 1.0f) {
        for (float &v : bad_) {
            v *= d;
        }
    }
    if (radius != bad_kernel_radius_ || falloff != bad_kernel_falloff_) {
        bad_kernel_dr_.clear();
        bad_kernel_dc_.clear();
        bad_kernel_w_.clear();
        const int32_t rad = static_cast<int32_t>(radius);
        const float fo = static_cast<float>(falloff);
        for (int32_t dr = -rad; dr <= rad; dr++) {
            for (int32_t dc = -rad; dc <= rad; dc++) {
                const int32_t ring = (dr < 0 ? -dr : dr) + (dc < 0 ? -dc : dc);
                if (ring > rad) {
                    continue;
                }
                float w = 1.0f;
                for (int32_t k = 0; k < ring; k++) {
                    w *= fo;
                }
                bad_kernel_dr_.push_back(dr);
                bad_kernel_dc_.push_back(dc);
                bad_kernel_w_.push_back(w);
            }
        }
        bad_kernel_radius_ = radius;
        bad_kernel_falloff_ = falloff;
    }
    const float dep = static_cast<float>(deposit);
    const size_t kernel_size = bad_kernel_w_.size();
    for (const uint32_t cell : bad_cells) {
        if (cell == 0u || cell >= map_size) {
            continue;
        }
        const int32_t loc0 = static_cast<int32_t>(cell) - 1;
        const int32_t row = loc0 / cols;
        const int32_t col = loc0 % cols;
        for (size_t k = 0; k < kernel_size; k++) {
            const int32_t nr = row + bad_kernel_dr_[k];
            const int32_t nc = col + bad_kernel_dc_[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) {
                continue;
            }
            const uint32_t ncell = static_cast<uint32_t>(nr * cols + nc) + 1u;
            if (ncell < map_size && map.is_free(ncell)) {
                bad_[ncell] += dep * bad_kernel_w_[k];
            }
        }
    }
    last_bad_tick_ = tick;
}

void TrafficFlow::compute_presence(const std::vector<uint32_t> &start_cells,
                                   const std::vector<uint32_t> &target_cells,
                                   uint32_t prefix_size, double presence_weight,
                                   TimePoint deadline, int tick) {
    (void)presence_weight;  // presence_weight_ уже выставлен в compute()
    const auto series_t0 = std::chrono::steady_clock::now();
    const uint32_t N = static_cast<uint32_t>(start_cells.size());
    const uint32_t effective_prefix = (prefix_size == 0) ? 50u : prefix_size;
    if (N == 0u) {
        ready_ = true;
        return;
    }

    const Graph &g = get_graph();
    const HeuristicMatrix &hm = get_hm();

    // tail_to_goal_[r] = min over dir of HM(node(path.back, dir), target).
    auto recompute_tail = [&](uint32_t r) {
        const auto &p = paths_[r];
        if (p.empty() || target_cells[r] == 0u) {
            tail_to_goal_[r] = HeuristicMatrix::kInvalidDist;
            return;
        }
        uint32_t best_tail = HeuristicMatrix::kInvalidDist;
        const uint32_t back_pos = p.back();
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            const uint32_t node = g.get_node(Position(back_pos, dir));
            if (node == 0u) {
                continue;
            }
            const uint32_t v = hm.get(node, target_cells[r]);
            if (v != HeuristicMatrix::kInvalidDist && v < best_tail) {
                best_tail = v;
            }
        }
        tail_to_goal_[r] = best_tail;
    };

    if (paths_.size() != static_cast<size_t>(N)) {
        paths_.assign(N, {});
    }
    if (tail_to_goal_.size() != static_cast<size_t>(N)) {
        tail_to_goal_.assign(N, HeuristicMatrix::kInvalidDist);
    }
    if (last_targets_.size() != static_cast<size_t>(N)) {
        last_targets_.assign(N, 0u);
    }
    if (last_starts_.size() != static_cast<size_t>(N)) {
        last_starts_.assign(N, 0u);
    }
    if (last_rebuilt_tick_.size() != static_cast<size_t>(N)) {
        last_rebuilt_tick_.assign(N, -1);
    }
    off_path_cache_.assign(N, {});
    // TrafficField: под tflow_build_traffic агрегируем paths_ → traffic_ ПОСЛЕ
    // rebuild (join-барьер launch_threads ниже). Иначе держим пустым (прежнее
    // поведение: snap.traffic_at == 0). assign(0) до агрегации — иначе OOB в ++.
    const bool build_traffic = get_config().planner.epibt.tflow_build_traffic;
    if (build_traffic) {
        const uint32_t map_size = static_cast<uint32_t>(get_map().get_size());
        traffic_.assign(map_size, 0u);
        traffic_in_.assign(static_cast<size_t>(map_size) * 4u, 0u);
    } else {
        traffic_.clear();
        traffic_in_.clear();
    }

    // Отбор агентов на перестройку ЭТОГО цикла (rolling по свежести — как просил
    // заказчик: «сортируй по тику последнего обновления, обновляй самых старых»):
    //  • disabled (target==0 / нет позиции) — сразу снимаем guide, вне бюджета.
    //  • Кандидаты = enabled-агенты; ключ приоритета: goal-changed / пустой путь →
    //    INT_MIN (маршрут невалиден, строим первыми); иначе тик последней перестройки
    //    (самые старые — раньше). nth_element берёт первые cap. Так guide каждого
    //    агента ограниченно устаревает (cap/цикл), а смены цели обновляются немедленно.
    // Полный перестрой всех N каждый цикл давал на rand-1500 ~36-тик лаг; rolling+cap
    // держит цикл дёшево → снимок публикуется часто → guide свеж.
    const int stamp = (tick >= 0) ? tick
                                  : (last_presence_tick_ >= 0 ? last_presence_tick_ : 0);
    std::vector<uint32_t> candidates;
    candidates.reserve(N);
    for (uint32_t a = 0; a < N; a++) {
        if (target_cells[a] == 0u || start_cells[a] == 0u) {
            if (!paths_[a].empty()) {
                paths_[a].clear();
            }
            tail_to_goal_[a] = HeuristicMatrix::kInvalidDist;
            last_targets_[a] = target_cells[a];
            last_starts_[a] = start_cells[a];
            continue;
        }
        last_starts_[a] = start_cells[a];
        candidates.push_back(a);
    }
    // Приоритет: сменившие цель / без пути → INT_MIN (маршрут невалиден, первыми),
    // иначе тик последней перестройки (самые старые — раньше).
    auto priority_key = [&](uint32_t a) -> long long {
        const bool dirty = (target_cells[a] != last_targets_[a]) || paths_[a].empty();
        return dirty ? std::numeric_limits<long long>::min()
                     : static_cast<long long>(last_rebuilt_tick_[a]);
    };
    // Сортируем кандидатов по приоритету — обрабатываем от самых устаревших.
    // Перестраиваем СКОЛЬКО УСПЕЕМ за отпущенный deadline (TL): необработанные
    // (самые свежие) останутся на след. цикл, где их приоритет вырастет. cap —
    // опциональный верхний предел (0 = ограничение ТОЛЬКО по TL).
    std::sort(candidates.begin(), candidates.end(),
              [&](uint32_t x, uint32_t y) { return priority_key(x) < priority_key(y); });
    const uint32_t cap = get_config().planner.epibt.tflow_presence_rebuild_cap;
    const uint32_t rebuild_limit = (cap == 0u)
                                       ? static_cast<uint32_t>(candidates.size())
                                       : std::min<uint32_t>(cap, static_cast<uint32_t>(candidates.size()));

    // Параллельная перестройка: пул тёплых скретчей (по воркеру), воркеры идут
    // страйдом по ОТСОРТИРОВАННОМУ списку (высший приоритет — первым у всех воркеров)
    // и каждый останавливается по deadline. paths_[a]/tail/last_* пишутся ПОАГЕНТНО
    // (disjoint) → race-free; чтения presence_/graph/hm read-only (HM concurrent-read
    // безопасен: flagship parallel solve уже так читает).
    const uint32_t threads = get_config().threads;
    const uint32_t worker_count = std::max<uint32_t>(1u, threads == 0u ? 1u : threads);
    if (presence_scratch_.size() < worker_count) {
        presence_scratch_.resize(worker_count);
    }
    std::atomic<uint32_t> rebuilt_total{0};
    const uint32_t map_cols = get_map().get_cols();
    const uint32_t map_size = static_cast<uint32_t>(get_map().get_size());
    const auto &cfg_fw = get_config().planner.epibt;
    // Frank-Wolfe: несколько ИТЕРАЦИЙ параллельного best-response с self-exclusion —
    // каждый агент строит A* по traffic_ прошлой итерации, мнимо вычитая СВОЙ старый
    // путь (own_path), затем traffic_ пересобирается из свежих путей → сходимость к
    // равновесному распределению (агенты расходятся по путям). Иначе (не FW) — 1 проход
    // rolling-rebuild как раньше. Многопоточно (launch_threads); traffic_ read-only в
    // пределах итерации (пересборка после join-барьера) → race-free.
    const bool fw = cfg_fw.tflow_frank_wolfe && build_traffic;
    const uint32_t fw_iters =
            fw ? std::max<uint32_t>(1u, cfg_fw.tflow_iter_multiplier) : 1u;
    std::vector<std::vector<uint32_t>> fw_old_paths;
    bool fw_timed_out = false;
    for (uint32_t fw_it = 0; fw_it < fw_iters && !fw_timed_out; fw_it++) {
        if (fw) {
            fw_old_paths = paths_;  // снимок для self-exclusion этой итерации
        }
        if (rebuild_limit > 0u) {
            auto rebuild_range = [&](uint32_t worker_index) {
                TflowAStarScratch &scratch = presence_scratch_[worker_index];
                uint32_t did = 0;
                // FW перестраивает ВСЕХ кандидатов каждую итерацию; rolling — до cap.
                const uint32_t limit =
                        fw ? static_cast<uint32_t>(candidates.size()) : rebuild_limit;
                for (uint32_t i = worker_index; i < limit; i += worker_count) {
                    const uint32_t a = candidates[i];
                    const std::vector<uint32_t> *own =
                            fw && a < fw_old_paths.size() ? &fw_old_paths[a] : nullptr;
                    paths_[a] = compute_one_path(start_cells[a], target_cells[a],
                                                 effective_prefix, 0u, 0u, scratch, own);
                    recompute_tail(a);
                    last_targets_[a] = target_cells[a];
                    last_starts_[a] = start_cells[a];
                    last_rebuilt_tick_[a] = stamp;
                    if ((++did & 0x0Fu) == 0u
                        && std::chrono::steady_clock::now() >= deadline) {
                        break;  // TL исчерпан
                    }
                }
                rebuilt_total.fetch_add(did, std::memory_order_relaxed);
            };
            launch_threads(threads, rebuild_range);
        }
        // Пересобрать TrafficField из свежих paths_ (для след. FW-итерации A* и
        // congestion-штрафа). single-thread после join-барьера.
        if (build_traffic) {
            traffic_.assign(map_size, 0u);
            traffic_in_.assign(static_cast<size_t>(map_size) * 4u, 0u);
            for (uint32_t a = 0; a < N; a++) {
                const auto &pa = paths_[a];
                for (size_t i = 0; i < pa.size(); i++) {
                    const uint32_t pos = pa[i];
                    if (pos >= traffic_.size()) {
                        continue;
                    }
                    traffic_[pos]++;
                    if (i > 0) {
                        const uint32_t dir = dir_from_cells(map_cols, pa[i - 1], pos);
                        traffic_in_[static_cast<size_t>(pos) * 4u + dir]++;
                    }
                }
            }
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            fw_timed_out = true;
        }
    }

    ready_ = true;
#ifdef LORR_STATS
    {
        // Per-cycle метрики TrafficFlow для series-графика (viewer плашка trafficFlow):
        // время цикла, перестроено/кандидатов, deadline-timeout, отставание guide от
        // текущего тика (релевантность) и доля агентов на своём guide-пути (следование).
        TflowSeriesSample sample;
        sample.tick = tick >= 0 ? static_cast<long>(tick) : static_cast<long>(stamp);
        sample.compute_ms = std::chrono::duration<double, std::milli>(
                                    std::chrono::steady_clock::now() - series_t0)
                                    .count();
        sample.rebuilt = static_cast<long>(rebuilt_total.load());
        sample.candidates = static_cast<long>(candidates.size());
        sample.timed_out = fw_timed_out ? 1 : 0;
        long lag_sum = 0;
        long lag_max = 0;
        long on_path = 0;
        long counted = 0;
        double len_sum = 0.0;
        for (const uint32_t a : candidates) {
            if (a >= paths_.size() || paths_[a].empty()) {
                continue;
            }
            counted++;
            len_sum += static_cast<double>(paths_[a].size());
            if (a < last_rebuilt_tick_.size() && last_rebuilt_tick_[a] >= 0) {
                const long lag = static_cast<long>(stamp) - last_rebuilt_tick_[a];
                if (lag > 0) {
                    lag_sum += lag;
                    if (lag > lag_max) {
                        lag_max = lag;
                    }
                }
            }
            if (a < start_cells.size()) {
                const uint32_t pos = start_cells[a];
                for (const uint32_t cell : paths_[a]) {
                    if (cell == pos) {
                        on_path++;
                        break;
                    }
                }
            }
        }
        if (counted > 0) {
            sample.lag_avg = static_cast<double>(lag_sum) / static_cast<double>(counted);
            sample.lag_max = lag_max;
            sample.on_path_frac =
                    static_cast<double>(on_path) / static_cast<double>(counted);
            sample.path_len_avg = len_sum / static_cast<double>(counted);
        }
        tflow_series_note(sample);
    }
#endif
    DEBUG_LOG("[TFLOW] presence compute: agents=", N, ", prefix=", effective_prefix,
              ", candidates=", candidates.size(), ", limit=", rebuild_limit,
              ", rebuilt=", rebuilt_total.load(), ", threads=", threads, ", tick=", tick);
}

} // namespace straple
