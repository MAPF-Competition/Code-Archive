#include <planner/epibtx/epibtx_internal.hpp>

#include <planner/epibtx/agent_priority.hpp>

namespace straple {
// Debug trace state. g_epibtx_debug_tick is stamped by the dispatch layer
// before solve(); g_epibtx_debug_trace is derived internally in
// update_trace_active() from the env-configured trace tick range.
bool g_epibtx_debug_trace = false;
int g_epibtx_debug_tick = -1;

bool EPIBTX::primitive_lock_allows(const Agent &robot, uint32_t desired, uint32_t delay_prefix_override) {
    const auto &op = get_operations()[desired];
    if (op.empty()) {
        return false;
    }
    const ActionType first = op[0];
    // in-primitive перевешивает in_delay: ActionModel::result_state продолжает
    // уже стартовавший примитив независимо от внешней команды (W только
    // паузит state). Физически edges6/next_cell заняты до конца примитива,
    // поэтому forced F/R/C-резервация обязательна, даже если delay активен.
    if (robot.in_forward_primitive()) {
        return first == ActionType::FORWARD;
    }
    if (robot.in_clockwise_rotation_primitive()) {
        return first == ActionType::ROTATE;
    }
    if (robot.in_counter_rotation_primitive()) {
        return first == ActionType::COUNTER_ROTATE;
    }
    // Агент в delay вне примитива: Simulator::move принудительно подменит
    // action на W (validate_actions_with_delay). Под флагом
    // config.planner.epibtx.enable_delay_handling forced'жим op[0]==WAIT,
    // чтобы planner не резервировал next_cell / 6 edges6 для движения,
    // которого не случится. По умолчанию off — single-run fulfill-A
    // показал регрессию ~−1.8% net (см. readme/planners/epibtx/epibtx_delay.md).
    if (robot.in_delay && get_config().planner.epibtx.enable_delay_handling) {
        return first == ActionType::WAIT;
    }
    // delay_wait_prefix (X): агент in_delay «ещё X тиков простоит» → допускаем
    // только op, чьи первые min(X, depth) действия == WAIT. next_cell на этих
    // шагах не резервируется; при X>0 пул содержит WCF/WRF (см. verify_operation),
    // поэтому агент может ДОВЕРНУТЬСЯ к цели уже во время delay. X=0 → no-op.
    // delay_prefix_override: kDelayPrefixUseConfig → fixed config (default для
    // прочих подклассов); иначе — переданный fixed/adaptive per-agent X.
    const uint32_t delay_wait_prefix = (delay_prefix_override == kDelayPrefixUseConfig)
            ? get_config().planner.epibtx.delay_wait_prefix
            : delay_prefix_override;
    if (robot.in_delay && delay_wait_prefix > 0) {
        const uint32_t prefix = std::min<uint32_t>(delay_wait_prefix, static_cast<uint32_t>(op.size()));
        for (uint32_t step = 0; step < prefix; step++) {
            if (op[step] != ActionType::WAIT) {
                return false;
            }
        }
        return true;
    }
    // FREE робот (move_phase == WAIT, primitive_progress на границе, не в
    // delay): допустимы все 4 первых действия.
    return true;
}

const Path &EPIBTX::op_nodes_path(uint32_t r, uint32_t op) const {
    const size_t idx = static_cast<size_t>(r) * local_ops_size_ + op;
    if (idx < local_op_nodes_.size()) {
        return local_op_nodes_[idx];
    }
    return oneshot_nodes_path(robots[r].node, op);
}

const Path &EPIBTX::op_edges_path(uint32_t r, uint32_t op) const {
    const size_t idx = static_cast<size_t>(r) * local_ops_size_ + op;
    if (idx < local_op_edges_.size()) {
        return local_op_edges_[idx];
    }
    return oneshot_edges_path(robots[r].node, op);
}

const Path &EPIBTX::op_poses_path(uint32_t r, uint32_t op) const {
    const size_t idx = static_cast<size_t>(r) * local_ops_size_ + op;
    if (idx < local_op_poses_.size()) {
        return local_op_poses_[idx];
    }
    return oneshot_poses_path(robots[r].node, op);
}

bool EPIBTX::validate_path(uint32_t r, uint32_t desired) const {
    ASSERT(r < robots.size(), 310, "invalid r");
    ASSERT(desired < get_operations().size(), 311, "invalid desired");
    return op_poses_path(r, desired)[0] > 0;
}

namespace {

// action_cost = max primitive_duration по всем роботам (>=1). При всех FREE
// роботах (duration=0) возвращает 1 (degenerate, эквивалент per-depth). Порт
// infer_action_cost из удалённого форка EPIBTX_TICK для per-tick reservation mode.
[[nodiscard]] uint32_t infer_action_cost(const World &robots) {
    int16_t mx = 0;
    for (uint32_t i = 0; i < robots.size(); i++) {
        if (robots[i].primitive_duration > mx) {
            mx = robots[i].primitive_duration;
        }
    }
    if (mx <= 0) {
        return 1;
    }
    return static_cast<uint32_t>(mx);
}

// Per-tick reservation iteration (порт for_each_reservation из удалённого форка EPIBTX_TICK):
// проходит путь desired тика-по-тику и вызывает callback'и для vertex / edge
// resources на каждом slot. Δ = action_cost.
//   F (prev → next): vertex prev на slots [base, base+Δ-2]; vertex next на
//     base+Δ-1; 6 directed edges (forward_edges от prev) на base+Δ-1.
//     Δ=1 (degenerate): prev и next на base, edges на base.
//   R / C / W: vertex prev на slots [base, base+Δ-1].
// base = d × action_cost. Прекращает обход, если last_slot выходит за time_slots.
template <class VertexFn, class EdgeFn>
void for_each_tick_reservation(const World &robots, uint32_t r, uint32_t desired,
                               uint32_t action_cost, uint32_t time_slots,
                               VertexFn &&vertex_fn, EdgeFn &&edge_fn) {
    const auto &op = get_operations()[desired];
    const auto &nodes_path = oneshot_nodes_path(robots[r].node, desired);
    const auto &poses_path = oneshot_poses_path(robots[r].node, desired);

    uint32_t prev_node = robots[r].node;
    uint32_t prev_pos = get_graph().get_pos(prev_node).get_pos();

    const uint32_t depth = get_config().planner.epibt.depth;
    for (uint32_t d = 0; d < depth; d++) {
        const uint32_t next_pos = poses_path[d];
        const uint32_t next_node = nodes_path[d];
        const ActionType a = op[d];
        const uint32_t base = d * action_cost;
        const uint32_t last_slot = base + action_cost - 1;
        if (last_slot >= time_slots) {
            return;
        }

        if (a == ActionType::FORWARD) {
            if (action_cost >= 2) {
                for (uint32_t k = base; k < last_slot; k++) {
                    vertex_fn(prev_pos, k);
                }
            } else {
                vertex_fn(prev_pos, base);
            }
            if (next_pos != prev_pos) {
                vertex_fn(next_pos, last_slot);
            }
            const std::array<uint32_t, 6> &dir_edges = get_graph().get_forward_edges(prev_node);
            for (const uint32_t edge_id : dir_edges) {
                if (edge_id == 0) {
                    continue;
                }
                edge_fn(edge_id, last_slot);
            }
        } else {
            for (uint32_t k = base; k <= last_slot; k++) {
                vertex_fn(prev_pos, k);
            }
        }

        prev_node = next_node;
        prev_pos = next_pos;
    }
}

// Tick-TRUE reservation iteration (reservation_mode 2): время таблицы ≈ реальному
// времени симулятора. Отличия от for_each_tick_reservation (mode 1, uniform Δ):
//   - длительности честные: W = 1 тик (Simulator потребляет staged-W за один
//     move), F/R/C = action_cost тиков;
//   - фаза: mid-primitive робот (primitive_lock форсит op[0] = продолжение)
//     завершает первый оп за (primitive_duration − primitive_progress) тиков,
//     а не за полное окно;
//   - tail-hold: после конца опа финальная клетка удерживается до time_slots
//     (агент физически стоит там до следующего solve) — временной аналог
//     trailing-W резервации mode 0.
// Пер-действие форма повторяет mode 1 (подтверждена корректной в iter1):
// F — prev на [t, t+d−1), next и masked forward_edges на t+d−1 (d==1 —
// prev на t+d−1 вместо пустого диапазона); R/C/W — prev на [t, t+d).
// Тихих обрезок нет: выход за time_slots = ASSERT (урок planning-14).
template <class VertexFn, class EdgeFn>
void for_each_ticktrue_reservation(const World &robots, uint32_t r, uint32_t desired,
                                   uint32_t action_cost, uint32_t time_slots,
                                   uint32_t release_lag, uint32_t tail_hold_slots,
                                   uint32_t leadw_ticks, bool src_hold,
                                   VertexFn &&vertex_fn, EdgeFn &&edge_fn) {
    const auto &op = get_operations()[desired];
    const auto &nodes_path = oneshot_nodes_path(robots[r].node, desired);
    const auto &poses_path = oneshot_poses_path(robots[r].node, desired);

    uint32_t prev_node = robots[r].node;
    uint32_t prev_pos = get_graph().get_pos(prev_node).get_pos();

    const bool mid_primitive = robots[r].in_forward_primitive() ||
                               robots[r].in_clockwise_rotation_primitive() ||
                               robots[r].in_counter_rotation_primitive();
    uint32_t first_action_ticks = action_cost;
    if (mid_primitive) {
        const int32_t remaining_ticks = static_cast<int32_t>(robots[r].primitive_duration) -
                                        static_cast<int32_t>(robots[r].primitive_progress);
        if (remaining_ticks >= 1) {
            first_action_ticks = static_cast<uint32_t>(remaining_ticks);
        } else {
            first_action_ticks = 1;
        }
    }

    const uint32_t depth = get_config().planner.epibt.depth;
    uint32_t tick = 0;
    bool seen_non_wait = false;
    for (uint32_t d = 0; d < depth; d++) {
        const uint32_t next_pos = poses_path[d];
        const uint32_t next_node = nodes_path[d];
        const ActionType action = op[d];
        uint32_t duration;
        if (action == ActionType::WAIT) {
            duration = seen_non_wait ? 1u : leadw_ticks;
        } else {
            duration = action_cost;
            seen_non_wait = true;
        }
        if (d == 0 && mid_primitive) {
            duration = first_action_ticks;
        }
        const uint32_t last_slot = tick + duration - 1;
        ASSERT(last_slot < time_slots, 380, "ticktrue reservation exceeds time_slots");

        if (action == ActionType::FORWARD) {
            if (src_hold) {
                if (duration >= 2) {
                    for (uint32_t k = tick; k < last_slot; k++) {
                        vertex_fn(prev_pos, k);
                    }
                } else {
                    vertex_fn(prev_pos, last_slot);
                }
                // Release-lag: покидаемая клетка держится ещё release_lag тиков
                // после модельного освобождения (клип по горизонту, без ASSERT —
                // мягкий запас). При duration==1 prev занят на last_slot — сдвиг.
                const uint32_t lag_from = (duration >= 2) ? last_slot : last_slot + 1;
                const uint32_t lag_to = std::min(lag_from + release_lag, time_slots);
                for (uint32_t k = lag_from; k < lag_to; k++) {
                    vertex_fn(prev_pos, k);
                }
            }
            if (next_pos != prev_pos) {
                vertex_fn(next_pos, last_slot);
            }
            const std::array<uint32_t, 6> &dir_edges = get_graph().get_forward_edges(prev_node);
            for (const uint32_t edge_id : dir_edges) {
                if (edge_id == 0) {
                    continue;
                }
                edge_fn(edge_id, last_slot);
            }
        } else {
            for (uint32_t k = tick; k <= last_slot; k++) {
                vertex_fn(prev_pos, k);
            }
        }

        tick = last_slot + 1;
        prev_node = next_node;
        prev_pos = next_pos;
    }

    const uint32_t tail_end = static_cast<uint32_t>(std::min<uint64_t>(
            time_slots, static_cast<uint64_t>(tick) + tail_hold_slots));
    for (uint32_t k = tick; k < tail_end; k++) {
        vertex_fn(prev_pos, k);
    }
}

// Единая точка входа временных режимов резервации (reservation_mode != 0):
// mode 1 — legacy uniform-Δ per-tick, mode 2 — tick-true. Все пять сайтов
// (get_used / add_path / remove_path / reserve_skipped_full и их callbacks)
// ходят через неё, чтобы mode-ветвление жило в одном месте.
template <class VertexFn, class EdgeFn>
void for_each_time_reservation(uint32_t reservation_mode, const World &robots, uint32_t r,
                               uint32_t desired, uint32_t action_cost, uint32_t time_slots,
                               uint32_t release_lag, uint32_t tail_hold_slots,
                               uint32_t leadw_ticks, bool src_hold,
                               VertexFn &&vertex_fn, EdgeFn &&edge_fn) {
    if (reservation_mode == 1) {
        for_each_tick_reservation(robots, r, desired, action_cost, time_slots,
                                  std::forward<VertexFn>(vertex_fn),
                                  std::forward<EdgeFn>(edge_fn));
    } else {
        for_each_ticktrue_reservation(robots, r, desired, action_cost, time_slots,
                                      release_lag, tail_hold_slots, leadw_ticks, src_hold,
                                      std::forward<VertexFn>(vertex_fn),
                                      std::forward<EdgeFn>(edge_fn));
    }
}

// Depth-indexed reservation enumeration (reservation_mode 0, flagship). Единый
// источник правды о том, КАКИЕ ресурсы держит операция desired из start_node:
// на каждой depth ∈ [0, epibt.depth) — вершина poses_path[depth], и при FORWARD —
// направленные forward-рёбра (forward_edges, маскированы f_edge_mask при
// построении графа). Зеркалит per-tick аналог for_each_tick_reservation. Через
// него ходят ВСЕ mode-0 reader/writer'ы (get_used / add_path / remove_path /
// cleanup_used_via_prev_paths / reserve_skipped_full) — каждый со своим
// callback'ом (guard на pos==0, ASSERT, journal, soft-remove, force-or-skip).
// Параметризация «что резервировать» для ресёрча живёт здесь, в одном месте.
//
// prev_node продвигается ровно как в исходных сайтах (prev_node = nodes_path[d]),
// поэтому off-grid операции (poses_path всюду 0 → nodes_path всюду 0) дают
// forward_edges(0) = {0,...} и edge_fn не вызывается — это делает расхождение
// «add_path пропускает рёбра при to_pos==0 через continue» наблюдаемо
// эквивалентным (рёбер при to_pos==0 нет в любом случае).
template <class VertexFn, class EdgeFn>
void for_each_op_reservation(uint32_t start_node, uint32_t desired,
                             VertexFn &&vertex_fn, EdgeFn &&edge_fn) {
    const auto &op = get_operations()[desired];
    const Graph &graph = get_graph();

    // Обход операции по предпосчитанной per-(node, action) таблице: на каждой
    // depth берём ГОТОВЫЕ списки клеток и рёбер действия op[depth] из текущего
    // node и продвигаемся на next_node. Никакого вычисления ресурсов в hot-path
    // — только чтение (см. Graph::build_action_reservations). Байт-в-байт прежней
    // poses_path/forward_edges-модели на достижимых (validate_path) операциях.
    uint32_t node = start_node;
    const uint32_t total_depth = get_config().planner.epibt.depth;
    for (uint32_t depth = 0; depth < total_depth; depth++) {
        const Graph::ActionReservation resv =
                graph.get_action_reservation(node, static_cast<uint32_t>(op[depth]));
        for (uint32_t k = 0; k < resv.cell_count; k++) {
            vertex_fn(resv.cells[k], depth);
        }
        for (uint32_t k = 0; k < resv.edge_count; k++) {
            edge_fn(resv.edges[k], depth);
        }
        node = resv.next_node;
    }
}

// Stuck-in-primitive-F резервирует ОДНИ И ТЕ ЖЕ ресурсы одного F на КАЖДОМ слоте
// окна (не FFF-операцию): curr_cell, next_cell (forward от node) и 6 directed
// forward-рёбер от node. Единый источник правды для reserve_stuck_in_primitive_F
// (резерв) и stuck-ветки cleanup_used_via_prev_paths (симметричная очистка).
struct StuckFReservation {
    uint32_t curr_cell;
    uint32_t next_cell;
    std::array<uint32_t, 6> edges;
};

[[nodiscard]] StuckFReservation get_stuck_f_reservation(uint32_t node, uint32_t f_op) {
    const auto &poses_path = oneshot_poses_path(node, f_op);
    StuckFReservation res;
    res.curr_cell = get_graph().get_pos(node).get_pos();
    res.next_cell = poses_path[0];
    res.edges = get_graph().get_forward_edges(node);
    return res;
}

} // namespace

void EPIBTX::configure_collision() {
    const auto &cfg_epibtx = get_config().planner.epibtx;
    const uint32_t depth = get_config().planner.epibt.depth;
    // sentinel UINT32_MAX → «только последний шаг» = depth-1 (для depth>=1).
    const uint32_t raw_from = cfg_epibtx.collide_from_depth;
    collide_from_depth_ = (raw_from == static_cast<uint32_t>(-1))
                                  ? (depth >= 1u ? depth - 1u : 0u)
                                  : raw_from;
    collide_edges_ = cfg_epibtx.collide_edges;
    collide_emit_safe_ = cfg_epibtx.collide_emit_safe;
    collide_vertices_ = cfg_epibtx.collide_vertices;
    collide_score_gate_ = cfg_epibtx.collide_score_gate;
    collide_stuck_thr_ = cfg_epibtx.collide_stuck_thr;
    // penalty задаётся в единицах ~одной HM-клетки backbone-прогресса; update_score
    // оперирует smart_dist = dist·|operations| − desired, поэтому домножаем на
    // |operations|, чтобы collide_penalty≈1.0 был соизмерим с «одной клеткой».
    collide_penalty_scaled_ =
            cfg_epibtx.collide_penalty * static_cast<double>(get_operations().size());
}

// Список агентов на коллизионном слоте. add: телескопический штраф (пары) — r создаёт
// size новых пар → cur_score -= w·size; затем push. remove: swap-erase r, потом штраф по
// новому размеру (+w·size) — точно гасит add. Пустой список удаляется (память/clear).
// При in_multi_txn_ дописывают запись отката (RAW-undo членства; cur_score откатывается
// отдельно через score_ckpt, симметрично USED_POS).
void EPIBTX::collide_list_raw_add(std::unordered_map<uint64_t, std::vector<uint32_t>> &m,
                                  uint64_t key, uint32_t r) {
    m[key].push_back(r);
}

void EPIBTX::collide_list_raw_remove(std::unordered_map<uint64_t, std::vector<uint32_t>> &m,
                                     uint64_t key, uint32_t r) {
    const auto it = m.find(key);
    if (it == m.end()) {
        return;
    }
    std::vector<uint32_t> &v = it->second;
    for (std::size_t i = 0; i < v.size(); i++) {
        if (v[i] == r) {
            v[i] = v.back();
            v.pop_back();
            break;
        }
    }
    if (v.empty()) {
        m.erase(it);
    }
}

void EPIBTX::journal_collide_list(UndoKind kind, uint64_t key, uint32_t r) {
    if (!in_multi_txn_) {
        return;
    }
    multi_undo_log_.push_back({kind, static_cast<uint32_t>(key),
                               static_cast<uint32_t>(key >> 32), r});
}

void EPIBTX::collide_list_add(std::unordered_map<uint64_t, std::vector<uint32_t>> &m,
                              uint64_t key, uint32_t r) {
    journal_collide_list(&m == &collide_vlist_ ? UndoKind::VLIST_ADDED
                                               : UndoKind::ELIST_ADDED,
                         key, r);
    std::vector<uint32_t> &v = m[key];
    cur_score -= collide_penalty_scaled_ * static_cast<double>(v.size());
    v.push_back(r);
}

void EPIBTX::collide_list_remove(std::unordered_map<uint64_t, std::vector<uint32_t>> &m,
                                 uint64_t key, uint32_t r) {
    const auto it = m.find(key);
    if (it == m.end()) {
        return;
    }
    std::vector<uint32_t> &v = it->second;
    bool found = false;
    for (std::size_t i = 0; i < v.size(); i++) {
        if (v[i] == r) {
            journal_collide_list(&m == &collide_vlist_ ? UndoKind::VLIST_REMOVED
                                                       : UndoKind::ELIST_REMOVED,
                                 key, r);
            v[i] = v.back();
            v.pop_back();
            found = true;
            break;
        }
    }
    if (!found) {
        return;
    }
    cur_score += collide_penalty_scaled_ * static_cast<double>(v.size());
    if (v.empty()) {
        m.erase(it);
    }
}

bool EPIBTX::collect_collide_blockers(uint32_t r, std::vector<uint32_t> &strict_out,
                                      std::vector<uint32_t> &relaxed_out) const {
    strict_out.clear();
    relaxed_out.clear();
    const uint32_t no_owner = static_cast<uint32_t>(-1);
    bool ok = true;
    const auto add_distinct = [](std::vector<uint32_t> &v, uint32_t a) {
        if (std::find(v.begin(), v.end(), a) == v.end()) {
            v.push_back(a);
        }
    };
    for_each_op_reservation(
            robots[r].node, desires[r],
            [&](uint32_t to_pos, uint32_t depth) {
                if (!ok || to_pos == 0) {
                    return;
                }
                if (collide_vertex_allowed(depth)) {
                    const auto it = collide_vlist_.find(collide_key(to_pos, depth));
                    if (it != collide_vlist_.end()) {
                        for (const uint32_t a: it->second) {
                            if (a != r) {
                                add_distinct(relaxed_out, a);
                            }
                        }
                    }
                } else {
                    const uint32_t occ = used_pos(to_pos, depth);
                    if (occ != no_owner && occ != r) {
                        add_distinct(strict_out, occ);
                        if (strict_out.size() > multi_max_deps_) {
                            ok = false;
                        }
                    }
                }
            },
            [&](uint32_t edge_id, uint32_t depth) {
                if (!ok) {
                    return;
                }
                if (collide_edge_allowed(depth)) {
                    const auto it = collide_elist_.find(collide_key(edge_id, depth));
                    if (it != collide_elist_.end()) {
                        for (const uint32_t a: it->second) {
                            if (a != r) {
                                add_distinct(relaxed_out, a);
                            }
                        }
                    }
                } else {
                    const uint32_t occ = used_edge(edge_id, depth);
                    if (occ != no_owner && occ != r) {
                        add_distinct(strict_out, occ);
                        if (strict_out.size() >= 2) {
                            ok = false;
                        }
                    }
                }
            });
    if (!ok) {
        return false;
    }
    // Агент, мешающий и строго и на разрешённой глубине — строгий (его выталкиваем);
    // убираем из relaxed, чтобы не толкать дважды.
    if (!strict_out.empty() && !relaxed_out.empty()) {
        relaxed_out.erase(std::remove_if(relaxed_out.begin(), relaxed_out.end(),
                                  [&](uint32_t a) {
                                      return std::find(strict_out.begin(), strict_out.end(), a) !=
                                             strict_out.end();
                                  }),
                          relaxed_out.end());
    }
    return true;
}

uint32_t EPIBTX::get_used(uint32_t r) const {
    if (reservation_mode_ != 0) {
        uint32_t answer = static_cast<uint32_t>(-1);
        auto register_occ = [&](uint32_t occ) {
            if (occ == static_cast<uint32_t>(-1) || occ == r) {
                return;
            }
            if (answer == static_cast<uint32_t>(-1)) {
                answer = occ;
            } else if (answer != occ) {
                answer = static_cast<uint32_t>(-2);
            }
        };
        for_each_time_reservation(
                reservation_mode_, robots, r, desires[r], action_cost_, time_slots_,
                ticktrue_release_lag_, ticktrue_tail_slots_, ticktrue_leadw_ticks_, ticktrue_src_hold_,
                [&](uint32_t pos, uint32_t slot) {
                    if (answer == static_cast<uint32_t>(-2) || pos == 0) {
                        return;
                    }
                    register_occ(used_pos(pos, slot));
                },
                [&](uint32_t edge, uint32_t slot) {
                    if (answer == static_cast<uint32_t>(-2)) {
                        return;
                    }
                    register_occ(used_edge(edge, slot));
                });
        return answer;
    }

    uint32_t answer = static_cast<uint32_t>(-1);
    const uint32_t no_owner = static_cast<uint32_t>(-1);
    const uint32_t multi_owner = static_cast<uint32_t>(-2);

    // Агрегирует владельцев занятых слотов: -1 (никого), единственный owner, либо
    // -2 (≥2 различных). Order-independent: результат — множество occ-владельцев.
    // Совпадает с исходной mode-0 логикой (НЕ исключает occ==r, в отличие от
    // mode-1 ветки выше — сохранена побитово).
    auto register_occ = [&](uint32_t occ) {
        if (answer == no_owner) {
            answer = occ;
        } else if (answer != occ) {
            answer = multi_owner;
        }
    };

    // Модель списков: строгие глубины — single-owner used_pos/used_edge; разрешённые —
    // СПИСОК агентов collide_*list_. get_used возвращает любого блокера (для init_seed /
    // ASTAR). build_impl_collide использует collect_collide_blockers (раздельно strict/relaxed).
    // collide_enabled_=false → списков нет, разрешённых глубин нет → байт-в-байт исходный.
    for_each_op_reservation(
            robots[r].node, desires[r],
            [&](uint32_t to_pos, uint32_t depth) {
                if (answer == multi_owner || to_pos == 0) {
                    return;
                }
                if (collide_vertex_allowed(depth)) {
                    const auto it = collide_vlist_.find(collide_key(to_pos, depth));
                    if (it != collide_vlist_.end()) {
                        for (const uint32_t a: it->second) {
                            if (a != r) {
                                register_occ(a);
                                if (answer == multi_owner) {
                                    break;
                                }
                            }
                        }
                    }
                    return;
                }
                const uint32_t occ = used_pos(to_pos, depth);
                if (occ != no_owner) {
                    register_occ(occ);
                }
            },
            [&](uint32_t edge_id, uint32_t depth) {
                if (answer == multi_owner) {
                    return;
                }
                if (collide_edge_allowed(depth)) {
                    const auto it = collide_elist_.find(collide_key(edge_id, depth));
                    if (it != collide_elist_.end()) {
                        for (const uint32_t a: it->second) {
                            if (a != r) {
                                register_occ(a);
                                if (answer == multi_owner) {
                                    break;
                                }
                            }
                        }
                    }
                    return;
                }
                const uint32_t occ = used_edge(edge_id, depth);
                if (occ != no_owner) {
                    register_occ(occ);
                }
            });
    return answer;
}

void EPIBTX::add_path(uint32_t r) {
    ASSERT(r < robots.size(), 312, "invalid r");
    ASSERT(desires[r] < get_operations().size(), 313, "invalid desired");

    if (reservation_mode_ != 0) {
        for_each_time_reservation(
                reservation_mode_, robots, r, desires[r], action_cost_, time_slots_,
                ticktrue_release_lag_, ticktrue_tail_slots_, ticktrue_leadw_ticks_, ticktrue_src_hold_,
                [&](uint32_t pos, uint32_t slot) {
                    if (pos == 0) {
                        return;
                    }
                    ASSERT(pos < used_pos.rows(), 314, "invalid to_pos");
                    ASSERT(used_pos(pos, slot) == static_cast<uint32_t>(-1), 315, "pos already used");
                    used_pos(pos, slot) = r;
                },
                [&](uint32_t edge, uint32_t slot) {
                    ASSERT(edge < used_edge.rows(), 316, "invalid directed edge id");
                    ASSERT(used_edge(edge, slot) == static_cast<uint32_t>(-1), 317, "directed edge already used");
                    used_edge(edge, slot) = r;
                });
        update_score(r, desires[r], +1);
        return;
    }

    if (g_epibtx_debug_trace) {
        const auto &poses_path = oneshot_poses_path(robots[r].node, desires[r]);
        const uint32_t total_depth = get_config().planner.epibt.depth;
        std::ostringstream oss;
        oss << "[epibtx t=" << g_epibtx_debug_tick << "] add_path r=" << r
            << " op=" << op_to_string(desires[r]) << " poses=[";
        for (uint32_t depth = 0; depth < total_depth; depth++) {
            oss << (depth == 0 ? "" : ",") << poses_path[depth];
        }
        oss << "]";
        LOG(PLAN, DEBUG, oss.str());
    }

    // Skip off-grid sentinel (to_pos==0) симметрично с get_used: исходно add_path
    // ASSERT'ил на pos=0, что расходилось с get_used (тот возвращал -1 для off-grid
    // path). При to_pos==0 forward_edges(prev_node) пусты, поэтому edge-callback не
    // срабатывает — рёбра не резервируются, как в исходном continue-варианте.
    for_each_op_reservation(
            robots[r].node, desires[r],
            [&](uint32_t to_pos, uint32_t depth) {
                if (to_pos == 0) {
                    return;
                }
                // Модель списков: разрешённая глубина → r ВСТУПАЕТ в список слота
                // (несколько агентов на слоте — коллизия, штраф по парам). Строгая → r
                // владелец (ASSERT 315 что свободно). build_impl_collide гарантирует, что
                // строгие слоты op свободны до add_path.
                if (collide_vertex_allowed(depth)) {
                    collide_list_add(collide_vlist_, collide_key(to_pos, depth), r);
                    return;
                }
                ASSERT(to_pos < used_pos.rows(), 314, "invalid to_pos");
                if (g_epibtx_debug_trace && used_pos(to_pos, depth) != static_cast<uint32_t>(-1)) {
                    LOG(PLAN, ERROR, "[epibtx t=", g_epibtx_debug_tick, "] !!! ASSERT add_path r=", r,
                            " depth=", depth, " to_pos=", to_pos, " already owned by r=", used_pos(to_pos, depth));
                }
                ASSERT(used_pos(to_pos, depth) == static_cast<uint32_t>(-1), 315, "pos already used");
                journal_used_pos(to_pos, depth);
                used_pos(to_pos, depth) = r;
            },
            [&](uint32_t edge_id, uint32_t depth) {
                if (collide_edge_allowed(depth)) {
                    collide_list_add(collide_elist_, collide_key(edge_id, depth), r);
                    return;
                }
                ASSERT(edge_id < used_edge.rows(), 316, "invalid directed edge id");
                ASSERT(used_edge(edge_id, depth) == static_cast<uint32_t>(-1), 317, "directed edge already used");
                journal_used_edge(edge_id, depth);
                used_edge(edge_id, depth) = r;
            });

    update_score(r, desires[r], +1);
}

void EPIBTX::remove_path(uint32_t r) {
    ASSERT(r < robots.size(), 318, "invalid r");
    ASSERT(desires[r] < get_operations().size(), 319, "invalid desired");

    if (reservation_mode_ != 0) {
        for_each_time_reservation(
                reservation_mode_, robots, r, desires[r], action_cost_, time_slots_,
                ticktrue_release_lag_, ticktrue_tail_slots_, ticktrue_leadw_ticks_, ticktrue_src_hold_,
                [&](uint32_t pos, uint32_t slot) {
                    if (pos == 0) {
                        return;
                    }
                    ASSERT(pos < used_pos.rows(), 320, "invalid to_pos");
                    ASSERT(used_pos(pos, slot) == r, 321, "removing pos not owned by r");
                    used_pos(pos, slot) = static_cast<uint32_t>(-1);
                },
                [&](uint32_t edge, uint32_t slot) {
                    ASSERT(edge < used_edge.rows(), 322, "invalid directed edge id");
                    ASSERT(used_edge(edge, slot) == r, 323, "removing edge not owned by r");
                    used_edge(edge, slot) = static_cast<uint32_t>(-1);
                });
        update_score(r, desires[r], -1);
        return;
    }

    // Симметрично add_path: тот же набор ресурсов через for_each_op_reservation,
    // те же guard'ы на to_pos==0 / edge_id==0.
    for_each_op_reservation(
            robots[r].node, desires[r],
            [&](uint32_t to_pos, uint32_t depth) {
                if (to_pos == 0) {
                    return;
                }
                // Модель списков симметрично add_path: разрешённая глубина → r выходит
                // из списка слота. Строгая → r освобождает владение used_pos.
                if (collide_vertex_allowed(depth)) {
                    collide_list_remove(collide_vlist_, collide_key(to_pos, depth), r);
                    return;
                }
                ASSERT(to_pos < used_pos.rows(), 320, "invalid to_pos");
                ASSERT(used_pos(to_pos, depth) == r, 321, "removing pos not owned by r");
                journal_used_pos(to_pos, depth);
                used_pos(to_pos, depth) = static_cast<uint32_t>(-1);
            },
            [&](uint32_t edge_id, uint32_t depth) {
                if (collide_edge_allowed(depth)) {
                    collide_list_remove(collide_elist_, collide_key(edge_id, depth), r);
                    return;
                }
                ASSERT(edge_id < used_edge.rows(), 322, "invalid directed edge id");
                ASSERT(used_edge(edge_id, depth) == r, 323, "removing edge not owned by r");
                journal_used_edge(edge_id, depth);
                used_edge(edge_id, depth) = static_cast<uint32_t>(-1);
            });

    update_score(r, desires[r], -1);
}

// === Multi-dependency backtracking (порт механизма EPIBT5) ===
//
// Журнальные helper'ы. Каждый при in_multi_txn_ дописывает (slot, old_value)
// в multi_undo_log_ ПЕРЕД мутацией соответствующего слота. Вне транзакции
// (in_multi_txn_ == false) — единственный предсказуемый branch и return,
// поэтому baseline (multi_conflict OFF, build_multi_conflict не вызывается)
// побитово совпадает с прежним поведением.
void EPIBTX::journal_used_pos(uint32_t pos, uint32_t depth) {
    if (!in_multi_txn_) {
        return;
    }
    multi_undo_log_.push_back({UndoKind::USED_POS, pos, depth, used_pos(pos, depth)});
}

void EPIBTX::journal_used_edge(uint32_t edge, uint32_t depth) {
    if (!in_multi_txn_) {
        return;
    }
    multi_undo_log_.push_back({UndoKind::USED_EDGE, edge, depth, used_edge(edge, depth)});
}

void EPIBTX::journal_desires(uint32_t r) {
    if (!in_multi_txn_) {
        return;
    }
    multi_undo_log_.push_back({UndoKind::DESIRES, r, 0, desires[r]});
}

void EPIBTX::journal_visited(uint32_t r) {
    if (!in_multi_txn_) {
        return;
    }
    multi_undo_log_.push_back({UndoKind::VISITED, r, 0, visited[r]});
}

void EPIBTX::journal_visited_num(uint32_t r) {
    if (!in_multi_txn_) {
        return;
    }
    multi_undo_log_.push_back({UndoKind::VISITED_NUM, r, 0, visited_num[r]});
}

void EPIBTX::journal_curr_visited(uint32_t r) {
    if (!in_multi_txn_) {
        return;
    }
    multi_undo_log_.push_back({UndoKind::CURR_VISITED, r, 0, curr_visited[r]});
}

// Reverse-LIFO откат: проигрываем журнал от конца до checkpoint, восстанавливая
// каждый слот в записанное old_value. Поскольку для каждого слота записано
// значение НА МОМЕНТ ПЕРЕД мутацией, последовательное обратное проигрывание
// возвращает каждый слот к самому раннему (pre-checkpoint) значению — это
// точно то состояние, которое дал бы full restore_snapshot EPIBT5, но за
// O(объём работы транзакции), а не O(размера матриц). cur_score откатывается
// отдельно (один double, сохраняется в build_multi_conflict на checkpoint).
//
// Восстановление идёт ПРЯМЫМ присваиванием слота (не через add_path/remove_path),
// поэтому ASSERT-инварианты add_path/remove_path (==-1 на add, ==r на remove)
// здесь неприменимы: мы кладём ровно то raw-значение, которое было до мутации
// (это может быть -1 или произвольный robot id).
void EPIBTX::rollback_multi_undo(std::size_t checkpoint) {
    while (multi_undo_log_.size() > checkpoint) {
        const UndoEntry &entry = multi_undo_log_.back();
        switch (entry.kind) {
            case UndoKind::USED_POS:
                used_pos(entry.idx_a, entry.idx_b) = entry.old_value;
                break;
            case UndoKind::USED_EDGE:
                used_edge(entry.idx_a, entry.idx_b) = entry.old_value;
                break;
            case UndoKind::DESIRES:
                desires[entry.idx_a] = entry.old_value;
                break;
            case UndoKind::VISITED:
                visited[entry.idx_a] = entry.old_value;
                break;
            case UndoKind::VISITED_NUM:
                visited_num[entry.idx_a] = entry.old_value;
                break;
            case UndoKind::CURR_VISITED:
                curr_visited[entry.idx_a] = entry.old_value;
                break;
            case UndoKind::VLIST_ADDED:
                collide_list_raw_remove(collide_vlist_,
                        (static_cast<uint64_t>(entry.idx_b) << 32) | entry.idx_a, entry.old_value);
                break;
            case UndoKind::VLIST_REMOVED:
                collide_list_raw_add(collide_vlist_,
                        (static_cast<uint64_t>(entry.idx_b) << 32) | entry.idx_a, entry.old_value);
                break;
            case UndoKind::ELIST_ADDED:
                collide_list_raw_remove(collide_elist_,
                        (static_cast<uint64_t>(entry.idx_b) << 32) | entry.idx_a, entry.old_value);
                break;
            case UndoKind::ELIST_REMOVED:
                collide_list_raw_add(collide_elist_,
                        (static_cast<uint64_t>(entry.idx_b) << 32) | entry.idx_a, entry.old_value);
                break;
        }
        multi_undo_log_.pop_back();
    }
}

// Собирает множество различных агентов (≠ r, ≠ -1), занимающих хотя бы один
// слот на пути desires[r]. Зеркалит структуру обхода get_used: pos на каждой
// depth + 6 directed edges6 ТОЛЬКО при FORWARD (это ключевое отличие от
// EPIBT-base/EPIBT5, где edges_path[depth] — одно ненаправленное ребро).
// Bounded multi_max_deps_: при превышении overflow=true → caller делает skip.
// Помечает has_skipped_blocker (их нельзя remove_path, multi обязан bail).
void EPIBTX::recompute_order_and_power() {
    order.resize(robots.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](uint32_t lhs, uint32_t rhs) {
        return robots[lhs].priority < robots[rhs].priority;
    });

    order_weight_scratch.assign(robots.size(), 0);

    for (uint32_t i = 0; i < robots.size(); i++) {
        order_weight_scratch[order[i]] = i;
    }
    const int32_t max_weight = static_cast<int32_t>(robots.size()) + 1;

    // OBJ-веса (idea пользователя #1: крутить/убрать взвешивание агентов). Оба
    // default-off → байт-в-байт. Гейчены на target-семейства {SIMPLE,RANDOM,ROOM,MAZE}
    // (как robot_power_exponent) → no-op на warehouse/iron/eval.
    const auto &cfg_epibtx = get_config().planner.epibtx;

    const bool obj_uniform_power = cfg_epibtx.obj_uniform_power;
    const double obj_power_floor = cfg_epibtx.obj_power_floor;
    const MapType obj_power_mt = get_map_type();
    // RANDOM-only гейт obj_uniform_power: flatten лечит rand sacrificial-lock (+5%),
    // но вредит тесным maze/room → сужаем до RANDOM, изолируя rand-выигрыш.
    // default-off → гейт {SIMPLE,RANDOM,ROOM,MAZE} прежний (байт-в-байт).
    const bool obj_power_target =
            cfg_epibtx.obj_uniform_power_random_only
                    ? (obj_power_mt == MapType::RANDOM)
                    : (obj_power_mt == MapType::SIMPLE || obj_power_mt == MapType::RANDOM ||
                       obj_power_mt == MapType::ROOM || obj_power_mt == MapType::MAZE);

    // OBJ_STUCK_FLATTEN: поднять power ЗАСТРЯВШИХ хвостов (consec_wait >= thr) до 1.0,
    // сохранив exp3-градиент у прогрессирующих. Точечный анлок sacrificial-lock'а
    // (хвосты-жертвы становятся весомыми → unblock в их пользу net-positive для
    // consider()) БЕЗ полного uniform-уплощения, которое вредит тесным maze/room.
    // Гипотеза: меньше collateral → возможно помогает rand без вреда maze/room (un-gate).
    // thr=0 → off (байт-в-байт). random_only сужает эффект до MapType::RANDOM.
    const uint32_t stuck_flatten_thr = cfg_epibtx.obj_stuck_flatten_thr;
    const bool stuck_flatten_gate =
            stuck_flatten_thr > 0u &&
            (!cfg_epibtx.obj_stuck_flatten_random_only || obj_power_mt == MapType::RANDOM);
    const std::vector<int64_t> &stuck_flatten_sig =
            epibtx_deadlock_state().consec_wait_per_agent;
    const bool stuck_flatten_active =
            stuck_flatten_gate && stuck_flatten_sig.size() == robots.size();

    // OSC_BOOST («пчёлы», идея юзера): агент с consec_noprogress >= thr (двигался, но
    // HM до цели не падала) → power = max(power, osc_boost_power) → выигрывает
    // push-конфликт и вырывается из кружения. Аналог OBJ_STUCK_FLATTEN, но по
    // осцилляции (ловит движущихся пчёл, невидимых для consec_wait). thr=0 → off.
    const uint32_t osc_boost_thr = cfg_epibtx.osc_boost_thr;
    const double osc_boost_power = cfg_epibtx.osc_boost_power;
    const std::vector<int64_t> &osc_boost_sig =
            epibtx_deadlock_state().consec_noprogress_per_agent;
    const bool osc_boost_active =
            osc_boost_thr > 0u && osc_boost_sig.size() == robots.size();

    robot_power.resize(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        // OBJ_UNIFORM_POWER: убрать приоритет-взвешивание (вес=1 всем активным) —
        // LNS максимизирует ЧИСЛО продвигающихся агентов ≈ throughput.
        if (obj_uniform_power && obj_power_target) {
            robot_power[r] = robots[r].is_disable() ? 0.0 : 1.0;
            continue;
        }
        double power = (max_weight - order_weight_scratch[r]) * 1.0 / max_weight;
        if (robots[r].is_disable()) {
            power = 0;
        }
        // ROBOT_POWER_EXPONENT (iter8, SHIP 2026-06-06): экспонента приоритет-
        // силы. exp==2.0 → точная ветка power·power (std::pow(x,2.0) НЕ гарант.
        // бит-в-бит равна x·x). Дефолт 3.0 — валидированный 3-run выигрыш на
        // ЦЕЛЕВЫХ семействах (maze-A/B+room-A/B+rand-A/B/C/D +3.7%, tunnel +1.5%), НО на WAREHOUSE
        // регрессирует (fulfill-A −12.7%, safety-check blp21ewlx). Поэтому
        // map-gate: exp применяется только на {SIMPLE, RANDOM, ROOM, MAZE}
        // (simple/tunnel/maze-A/B+room-A/B+rand-A/B/C/D — цель сессии), иначе fallback на 2.0 (flagship).
        double power_exp = cfg_epibtx.robot_power_exponent;
        const MapType power_mt = get_map_type();
        const bool power_exp_target =
                power_mt == MapType::SIMPLE || power_mt == MapType::RANDOM ||
                power_mt == MapType::ROOM || power_mt == MapType::MAZE;
        if (!power_exp_target) {
            power_exp = 2.0;
        }
        power = (power_exp == 2.0) ? power * power : std::pow(power, power_exp);
        // OBJ_POWER_FLOOR: поднять вес хвоста очереди (low-priority, power0^exp≈0.001)
        // — LNS начинает ценить их unblocking/convoy-ходы. max(power,0)==power no-op.
        if (obj_power_floor > 0.0 && power_exp_target && !robots[r].is_disable()) {
            power = std::max(power, obj_power_floor);
        }
        // OBJ_STUCK_FLATTEN: застрявший хвост (длинная серия W) → вес 1.0 (как near-goal),
        // делая sacrificial-unblock в его пользу net-positive для consider() / build-order.
        if (stuck_flatten_active && !robots[r].is_disable() &&
            stuck_flatten_sig[r] >= static_cast<int64_t>(stuck_flatten_thr)) {
            power = 1.0;
        }
        // OSC_BOOST: пчела (движется впустую osc_boost_thr раундов) → power boost,
        // чтобы её прогрессивная op выиграла захват ресурсов в push-цепочке.
        if (osc_boost_active && !robots[r].is_disable() &&
            osc_boost_sig[r] >= static_cast<int64_t>(osc_boost_thr)) {
            power = std::max(power, osc_boost_power);
        }
        robot_power[r] = power;
    }

    // TASK 60 (planning-52): ORDER_STUCK — непрерывный anti-starvation aging
    // ПОВЕРХ rank-градиента: застрявший (consec_wait >= thr) получает
    // += λ·min(1, over/scale) и плавно поднимается в порядке, не уплощая
    // градиент прогрессирующих (vs бинарный stuck_flatten → 1.0). λ=0 → off.
    const double order_stuck_lambda = cfg_epibtx.order_stuck_lambda;
    if (order_stuck_lambda > 0.0) {
        const std::vector<int64_t> &order_stuck_sig =
                epibtx_deadlock_state().consec_wait_per_agent;
        const int64_t order_stuck_thr = static_cast<int64_t>(cfg_epibtx.order_stuck_thr);
        const double order_stuck_scale = cfg_epibtx.order_stuck_scale;
        if (order_stuck_sig.size() == robots.size() && order_stuck_scale > 0.0) {
            for (uint32_t r = 0; r < robots.size(); r++) {
                if (robots[r].is_disable() || order_stuck_sig[r] < order_stuck_thr) {
                    continue;
                }
                const double over =
                        static_cast<double>(order_stuck_sig[r] - order_stuck_thr);
                robot_power[r] += order_stuck_lambda
                        * std::min(1.0, over / order_stuck_scale);
            }
        }
    }

    // AGENT_PRIORITY (default OFF — eval #77/#78: fulfill-C −28%, fulfill-A/orz/room-A
    // регресс): distance + stuck → robot_power, замена rank-градиента выше (A/B: env
    // LORR_EPIBTX_AGENT_PRIORITY_ENABLE=1).
    if (cfg_epibtx.agent_priority_enable) {
        AgentPriorityParams ap_params;
        ap_params.dist_lambda  = cfg_epibtx.agent_priority_dist_lambda;
        ap_params.near_high    = cfg_epibtx.agent_priority_near_high;
        ap_params.full_task    = cfg_epibtx.agent_priority_full_task;
        ap_params.stuck_lambda = cfg_epibtx.agent_priority_stuck_lambda;
        ap_params.stuck_thr    = cfg_epibtx.agent_priority_stuck_thr;
        ap_params.stuck_scale  = cfg_epibtx.agent_priority_stuck_scale;
        agent_priority().compute(robots, g_epibtx_debug_tick, ap_params,
                                 epibtx_deadlock_state().consec_wait_per_agent, robot_power);
    }

    // PRIORITY_FIELD: per-cell множители приоритета из PRIORITY-блока
    // guidance_graphs/<map>.txt (рисуются в GG-редакторе, слой "agent
    // priority"). Агент, стоящий в размеченной клетке, получает
    // robot_power × multiplier — строится раньше «паровозика», его желаемый
    // ход (например поворот с перекрёстка) выигрывает захват ресурсов.
    // Поле пустое (флаг off / блока нет) → ветка не исполняется, байт-в-байт.
    // Применяется ПОСЛЕ всех power-модификаторов (exponent/floor/flatten),
    // чтобы множитель не срезался ими; при активном поле сортируем и в
    // uniform-ветке (все 1.0 × field → порядок задаёт именно поле).
    // Назначение приоритета целиком внутри AgentPriority (agent_priority.hpp):
    // мгновенный множитель клетки либо persistent decay-хвост (PEAK/EMA).
    const PriorityField &priority_field = get_priority_field();
    const bool priority_field_active = !priority_field.empty();
    if (priority_field_active) {
        // CORE-11 turners-only: boost перекрёстка только агентам, которым нужен поворот
        // (forward-ход НЕ уменьшает HM к цели). Прямопроходящий «паровоз» пропускается.
        const std::vector<uint8_t> *turners_ptr = nullptr;
        std::vector<uint8_t> turners_mask;
        if (cfg_epibtx.priority_field_turners_only) {
            turners_mask.assign(robots.size(), 0);
            for (uint32_t r = 0; r < robots.size(); r++) {
                if (robots[r].is_disable()) {
                    continue;
                }
                const uint32_t target = robots[r].target;
                if (target == 0) {
                    continue;
                }
                const uint32_t cur_node = robots[r].node;
                const uint32_t hm_cur = get_hm().get(cur_node, target);
                if (hm_cur == 0 || hm_cur == HeuristicMatrix::kInvalidDist) {
                    continue;  // на цели / недостижимо — не turner
                }
                const uint32_t fwd_node =
                        get_graph().get_to_node(cur_node, static_cast<uint32_t>(ActionType::FORWARD));
                const bool forward_reduces_hm =
                        fwd_node != 0 && get_hm().get(fwd_node, target) < hm_cur;
                turners_mask[r] = forward_reduces_hm ? 0u : 1u;  // forward не помогает → поворот
            }
            turners_ptr = &turners_mask;
        }
        // TASK 60 (planning-52): order_field_lambda > 0 → поле как аддитивная
        // КОМПОНЕНТА формулы (+= λ·(mult−1)) ВМЕСТО post-множителя — ровно одно
        // из двух мест, двойного счёта нет. λ=0 (default) → прежний apply().
        if (cfg_epibtx.order_field_lambda > 0.0) {
            agent_priority().apply_additive(robots, priority_field, g_epibtx_debug_tick,
                                            cfg_epibtx.priority_field_decay,
                                            cfg_epibtx.priority_field_boost_ema,
                                            cfg_epibtx.order_field_lambda,
                                            robot_power, turners_ptr);
        } else {
            agent_priority().apply(robots, priority_field, g_epibtx_debug_tick,
                                   cfg_epibtx.priority_field_decay,
                                   cfg_epibtx.priority_field_boost_ema, robot_power,
                                   turners_ptr);
        }
    }

    // HEAT_PRIORITY: динамический аналог PriorityField из movement_heatmap —
    // агент, СТОЯЩИЙ в горячей клетке, получает power × (1 + λ·norm(heat)):
    // строится раньше «паровозика», его ход выигрывает захват ресурсов, пробка
    // рассасывается с головы. Читает published_-снапшот (заморожен на весь solve,
    // publish в launch при idle-worker'е) → race-free. λ=0 (default) → ветка не
    // исполняется → байт-в-байт; сбор heatmap'а гейтится и на этот λ (executor).
    const double heat_priority_lambda = cfg_epibtx.heat_priority_lambda;
    bool heat_priority_applied = false;
    if (heat_priority_lambda > 0.0
        && (!cfg_epibtx.heat_priority_random_only || obj_power_mt == MapType::RANDOM)) {
        const MovementHeatmap &heatmap = get_movement_heatmap();
        const float field_max = heatmap.read_max();
        if (field_max > 1e-6f) {
            const double inv_max = 1.0 / static_cast<double>(field_max);
            for (uint32_t r = 0; r < robots.size(); r++) {
                if (robots[r].is_disable()) {
                    continue;
                }
                const float heat = heatmap.get(robots[r].pos.get_pos());
                if (heat > 0.0f) {
                    robot_power[r] *= 1.0
                            + heat_priority_lambda * static_cast<double>(heat) * inv_max;
                    heat_priority_applied = true;
                }
            }
        }
    }



    // PLANNER-THROTTLE (Combined disabling-agents, задачи 26/35): активными
    // остаются ceil(throttle_fraction·N_tasked) агентов, БЛИЖАЙШИХ к своим целям
    // (HM node→target); остальным с НЕПОЧАТОЙ задачей (!task_opened — ни один
    // waypoint не пройден; targets.size() это не кодирует при 3+ waypoint'ах;
    // открывших pickup не трогаем — довозят) подменяется цель:
    // target := своя клетка (стоит, desired=WAIT, уступает push-chain'ом и
    // возвращается) либо ближайшая парковка ParkingField (throttle_retreat —
    // уходит в угол/тупик, не в проход). Подмена ДО init_smart_dist_dp (порядок
    // clear()) → dp/desires строятся уже к новой цели. throttle_power_scale
    // дополнительно умножает вес выключенных (0 = нулевой вклад в objective/LNS;
    // 1.0 = не трогать). ⚠ Несовместимо с MSEPIBTX (его concept_target построен
    // из targets в ctor). fraction >= 1.0 (default) → блок пропущен → байт-в-байт.
    const double throttle_fraction = cfg_epibtx.throttle_fraction;
    bool throttle_power_scaled = false;
    if (throttle_fraction < 1.0 && robots.size() > 0) {
        std::vector<std::pair<uint32_t, uint32_t>> parkable_by_dist;
        parkable_by_dist.reserve(robots.size());
        uint64_t tasked_total = 0;
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (robots[r].is_disable() || robots[r].target == 0 || robots[r].targets.empty()) {
                continue;
            }
            tasked_total++;
            if (!robots[r].task_opened && robots[r].targets.size() >= 2) {
                parkable_by_dist.push_back(
                        {get_hm().get(robots[r].node, robots[r].target), r});
            }
        }
        const uint64_t active_cap = static_cast<uint64_t>(std::ceil(
                std::max(0.0, throttle_fraction) * static_cast<double>(tasked_total)));
        const uint64_t opened_always_active = tasked_total - parkable_by_dist.size();
        const uint64_t parkable_quota =
                (opened_always_active >= active_cap) ? 0 : active_cap - opened_always_active;
        if (parkable_quota < parkable_by_dist.size()) {
            std::nth_element(
                    parkable_by_dist.begin(),
                    parkable_by_dist.begin() + static_cast<long>(parkable_quota),
                    parkable_by_dist.end());
            const bool throttle_retreat = cfg_epibtx.throttle_retreat;
            const double throttle_power_scale = cfg_epibtx.throttle_power_scale;
            for (size_t i = static_cast<size_t>(parkable_quota);
                 i < parkable_by_dist.size(); i++) {
                const uint32_t r = parkable_by_dist[i].second;
                const uint32_t own_cell = robots[r].pos.get_pos();
                uint32_t park_target = own_cell;
                if (throttle_retreat) {
                    const uint32_t parking = get_parking_field().nearest_parking(own_cell);
                    if (parking != 0) {
                        park_target = parking;
                    }
                }
                robots[r].target = park_target;
                robots[r].targets.assign(1, park_target);
                if (throttle_power_scale != 1.0) {
                    robot_power[r] *= throttle_power_scale;
                    throttle_power_scaled = true;
                }
            }
        }
    }

    if (!(obj_uniform_power && obj_power_target) || priority_field_active
        || heat_priority_applied || throttle_power_scaled
        || cfg_epibtx.agent_priority_enable) {
        std::stable_sort(order.begin(), order.end(), [&](uint32_t lhs, uint32_t rhs) {
            return std::tie(robot_power[lhs], lhs) > std::tie(robot_power[rhs], rhs);
        });
    }

    // NEAR_GOAL_DEPRIO (RANDOM-only): понизить power near-goal БЛОКЕРОВ (HM-dist до цели
    // <= thr) множителем factor — применяется ПОСЛЕ сорта (не меняет build-order, только
    // consider()-objective). Урок stuck-flatten: lock держит near-goal high-вес → его WAIT
    // score-дорогой; снижение веса блокера делает sacrificial ещё выгоднее (vs uniform,
    // равняющий всех до 1). Контр-гипотеза: пересакрифайсит → срежет imminent-завершения.
    // dist=0 (default) → off → байт-в-байт. RANDOM-only (sacrificial вреден на tight).
    const uint32_t neargoal_deprio_dist = cfg_epibtx.neargoal_deprio_dist;
    if (neargoal_deprio_dist > 0u && obj_power_mt == MapType::RANDOM) {
        const double neargoal_deprio_factor = cfg_epibtx.neargoal_deprio_factor;
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (robots[r].is_disable()) {
                continue;
            }
            const uint32_t tgt = robots[r].target;
            if (tgt == 0) {
                continue;
            }
            if (static_cast<uint32_t>(get_hm().get(robots[r].node, tgt)) <= neargoal_deprio_dist) {
                robot_power[r] *= neargoal_deprio_factor;
            }
        }
    }

    // STUCK_TIE_BREAK: agents с консекутивно-длинной серией W (cross-tick state
    // из epibtx_deadlock_state) поднимаются в order. Без изменения priority/power
    // — только pre-sort'нутый order'у tie-break. Threshold: stuck ≥ N → "qualifies".
    // Внутри qualified — DESC по stuck count.
    // Env: LORR_EPIBTX_STUCK_TIEBREAK=1, LORR_EPIBTX_STUCK_TIEBREAK_THR=N (default 50).
    const bool stuck_tb_enabled = cfg_epibtx.stuck_tiebreak;
    const int64_t stuck_tb_thr = static_cast<int64_t>(cfg_epibtx.stuck_tiebreak_thr);
    if (stuck_tb_enabled) {
        const std::vector<int64_t> &stuck = epibtx_deadlock_state().consec_wait_per_agent;
        if (stuck.size() == robots.size()) {
            const int64_t thr = stuck_tb_thr;
            std::stable_sort(order.begin(), order.end(),
                    [&stuck, thr](uint32_t lhs, uint32_t rhs) -> bool {
                        const int64_t sl = stuck[lhs];
                        const int64_t sr = stuck[rhs];
                        const bool ql = sl >= thr;
                        const bool qr = sr >= thr;
                        if (ql != qr) return ql;
                        if (ql && sl != sr) return sl > sr;
                        return false;
                    });
        }
    }

    // TASK 60 (planning-52): objective_power — вес агента в OBJECTIVE, развязанный
    // от веса ПОРЯДКА robot_power (см. epibtx.hpp). Заполняется ПОСЛЕ всех
    // power-модификаторов (включая neargoal_deprio, который и раньше был
    // objective-only правкой). mode 0 (default) — точная копия → байт-в-байт.
    objective_power.assign(robot_power.begin(), robot_power.end());
    const uint32_t objective_power_mode = cfg_epibtx.objective_power_mode;
    if (objective_power_mode == 1u) {
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (!robots[r].is_disable()) {
                objective_power[r] = 1.0;
            }
        }
    } else if (objective_power_mode == 2u) {
        const double objective_power_floor = cfg_epibtx.objective_power_floor;
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (!robots[r].is_disable()) {
                objective_power[r] = std::max(objective_power[r], objective_power_floor);
            }
        }
    }
}

void EPIBTX::cleanup_used_via_prev_paths() {
    // O(N × depth × 7) cleanup. Использует prev_node_for_cleanup_[r] (snapshot
    // robots[r].node ПЕРЕД обновлением на новый тик) + desires[r] (финальные
    // post-solve desires). Soft-remove: set vacant только если owner==r.
    //
    // Корректность для skipped_init: их paths были зарезервированы через
    // reserve_skipped_full (force-or-skip) — слоты могут быть owned кем-то
    // другим или собой. Soft-remove чистит только свои, что корректно.
    //
    // Корректность для FREE робота с desires=0 (WAIT): op[0] = WAIT, edges
    // path не резервируется, только pos на каждой depth. Soft-remove чистит
    // pos если owner==r.
    //
    // Спецветка для stuck-F (in_primitive FORWARD + in_delay): резервация
    // была НЕ по op-path, а одни-и-те-же ресурсы (curr_cell + next_cell +
    // 6 edges6) на ВСЕХ depth. Очищаем симметрично, иначе утечка.
    if (prev_node_for_cleanup_.size() != robots.size()) {
        return;
    }
    const uint32_t vacant = static_cast<uint32_t>(-1);
    const auto &operations = get_operations();
    const uint32_t total_depth = get_config().planner.epibt.depth;
    for (uint32_t r = 0; r < robots.size(); r++) {
        const uint32_t d = desires[r];
        if (d >= operations.size()) {
            continue;
        }
        const uint32_t start_node = prev_node_for_cleanup_[r];

        if (r < stuck_f_in_delay_.size() && stuck_f_in_delay_[r]) {
            // Спецветка: тот же набор ресурсов на всех depth (симметрично
            // reserve_stuck_in_primitive_F). Soft-remove только своих слотов.
            const StuckFReservation res = get_stuck_f_reservation(start_node, d);
            for (uint32_t depth = 0; depth < total_depth; depth++) {
                if (res.curr_cell < used_pos.rows() && used_pos(res.curr_cell, depth) == r) {
                    used_pos(res.curr_cell, depth) = vacant;
                }
                if (res.next_cell != 0 && res.next_cell < used_pos.rows() &&
                    used_pos(res.next_cell, depth) == r) {
                    used_pos(res.next_cell, depth) = vacant;
                }
                for (const uint32_t edge_id : res.edges) {
                    if (edge_id == 0) {
                        continue;
                    }
                    if (edge_id < used_edge.rows() && used_edge(edge_id, depth) == r) {
                        used_edge(edge_id, depth) = vacant;
                    }
                }
            }
            continue;
        }

        // Обычный op-path: soft-remove своих слотов через единый итератор.
        for_each_op_reservation(
                start_node, d,
                [&](uint32_t to_pos, uint32_t depth) {
                    if (to_pos < used_pos.rows() && used_pos(to_pos, depth) == r) {
                        used_pos(to_pos, depth) = vacant;
                    }
                },
                [&](uint32_t edge_id, uint32_t depth) {
                    if (edge_id < used_edge.rows() && used_edge(edge_id, depth) == r) {
                        used_edge(edge_id, depth) = vacant;
                    }
                });
    }
}

void EPIBTX::init_used_pos_edge_and_order() {
    recompute_order_and_power();
    // used_pos / used_edge — оба индексируются по [id][depth].
    // used_edge живёт в пространстве направленных рёбер (Graph::directed_edges_size).
    // Тяжёлая операция: O(map_size × depth) writes. На iron (3.4M cells, depth=3)
    // ≈ 49M cell writes. Вызывается ТОЛЬКО в ctor — clear() для reuse
    // использует cleanup_used_via_prev_paths (O(N × depth)).
    const uint32_t vacant = static_cast<uint32_t>(-1);
    const std::size_t depth = static_cast<std::size_t>(get_config().planner.epibt.depth);
    if (reservation_mode_ != 0) {
        // Худший случай tick-true раскладки — все depth действий по action_cost
        // тиков (mid-primitive остаток и W только короче) → тот же размер, что
        // у mode 1: depth × action_cost. Tail-hold пишет строго до time_slots_.
        action_cost_ = infer_action_cost(robots);
        time_slots_ = static_cast<uint32_t>(depth) * action_cost_;
        // Кламп лага к action_cost: больший лаг рискует самопересечением холдов
        // на return-trip операциях (dest той же клетки через 2+ окна) и смысла
        // не имеет (за окно клетку переиспользует сам агент).
        ticktrue_release_lag_ = std::min(
                get_config().planner.epibtx.ticktrue_release_lag, action_cost_);
        const uint64_t tail_slots_raw = static_cast<uint64_t>(
                get_config().planner.epibtx.ticktrue_tail_ac *
                        static_cast<double>(action_cost_) +
                0.5);
        ticktrue_tail_slots_ = static_cast<uint32_t>(
                std::min<uint64_t>(tail_slots_raw, time_slots_));
        ticktrue_leadw_ticks_ = std::max<uint32_t>(1, std::min(
                get_config().planner.epibtx.ticktrue_leadw_ticks, action_cost_));
        ticktrue_src_hold_ = get_config().planner.epibtx.ticktrue_src_hold;
        const std::size_t slots = static_cast<std::size_t>(time_slots_);
        used_pos.assign_shape_fill(static_cast<std::size_t>(get_map().get_size()), slots, vacant);
        used_edge.assign_shape_fill(static_cast<std::size_t>(get_graph().get_directed_edges_size()), slots, vacant);
        return;
    }
    used_pos.assign_shape_fill(static_cast<std::size_t>(get_map().get_size()), depth, vacant);
    used_edge.assign_shape_fill(static_cast<std::size_t>(get_graph().get_directed_edges_size()), depth, vacant);
    // EPIBTX2: списки коллизий — hash map (только занятые collidable-слоты), аллокации
    // нет, у флагмана пустые. Очищаются в clear().
    if (collide_enabled_) {
        collide_vlist_.clear();
        collide_elist_.clear();
    }
}

void EPIBTX::init_seed_desires() {
    // Bridge передаёт seed = vector(N, 0) (все WAIT-ops) для базовых epibt-планеров.
    // Для FREE-робота op[0]=WAIT валиден primitive-lock'ом. Для in-primitive робота
    // (IN_FORWARD/IN_ROTATE/IN_COUNTER_ROTATE) — нет: его desire forced на лучшего
    // кандидата из robot_desires[r] (отсортирован по smart_dist).
    //
    // ВАЖНО: in-primitive агенты резервируют ресурсы ПЕРВЫМИ, потому что их first
    // action принудителен (primitive_lock). Free агенты после этого выбирают seed,
    // который НЕ конфликтует с уже-зарезервированными.
    //
    // Возможна ситуация когда два in-progress F агента имеют пересекающиеся
    // forward_edges (shoulder-sweep) — solve физически невозможен (оба forced F).
    // В таком случае второй in-progress agent попадает в skipped_init_ — его
    // path НЕ резервируется в used_pos/used_edge, build для него пропускается
    // в solve(). Его desires остаётся forced F, executor оставит staged
    // actions неперезаписанным → ActionModel сам продолжит in-progress F.
    //
    // Helper: full reservation (vertex + edges) для skipped agents, БЕЗ
    // ASSERT'ов. Force-or-skip: если slot уже reserved кем-то — оставляем как
    // есть, не overwrite. Это даёт skipped agent его ресурсы там где можно,
    // и не ломает уже-резервированные.
    //
    // Раньше был vertex-only вариант — он оставлял edges незарезервированными
    // → other agents планировали F через shoulder-edges skipped'а → ActionModel
    // ловил continuous-time коллизии (на rand-A ~50 reject/tick).
    //
    // build_impl пропускает conflict resolution для skipped (см. ниже): get_used
    // может вернуть skipped как owner cell/edge, но remove_path для них не
    // вызывается → нет ASSERT 321/323 на partial reservation.
    auto reserve_skipped_full = [&](uint32_t r) {
        if (reservation_mode_ != 0) {
            for_each_time_reservation(
                    reservation_mode_, robots, r, desires[r], action_cost_, time_slots_,
                    ticktrue_release_lag_, ticktrue_tail_slots_, ticktrue_leadw_ticks_, ticktrue_src_hold_,
                    [&](uint32_t pos, uint32_t slot) {
                        if (pos == 0 || pos >= used_pos.rows() || slot >= used_pos.cols()) {
                            return;
                        }
                        if (used_pos(pos, slot) == static_cast<uint32_t>(-1)) {
                            used_pos(pos, slot) = r;
                        }
                    },
                    [&](uint32_t edge, uint32_t slot) {
                        if (edge >= used_edge.rows() || slot >= used_edge.cols()) {
                            return;
                        }
                        if (used_edge(edge, slot) == static_cast<uint32_t>(-1)) {
                            used_edge(edge, slot) = r;
                        }
                    });
            return;
        }
        // Force-or-skip через единый итератор: метим vacant-слоты своими, чужие
        // не трогаем. Без guard на to_pos==0 — исходно тоже его не было (для
        // валидных desires poses_path всюду != 0). PUSH-FIRST: skipped-агент НЕ
        // коллизит (он не строится в solve, выталкивать его нельзя) — просто
        // владеет свободным на всех глубинах (used_pos), как до коллизий.
        for_each_op_reservation(
                robots[r].node, desires[r],
                [&](uint32_t to_pos, uint32_t depth) {
                    if (to_pos < used_pos.rows() &&
                        used_pos(to_pos, depth) == static_cast<uint32_t>(-1)) {
                        used_pos(to_pos, depth) = r;
                    }
                },
                [&](uint32_t edge_id, uint32_t depth) {
                    if (edge_id < used_edge.rows() &&
                        used_edge(edge_id, depth) == static_cast<uint32_t>(-1)) {
                        used_edge(edge_id, depth) = r;
                    }
                });
    };

    // Спецветка для in_primitive FORWARD + in_delay: F физически не
    // завершится пока delay активен (ActionModel.cpp::result_state с
    // executed_action=W возвращает unchanged state, counter не tick'ает).
    // На всех depth резервируем ОДНИ И ТЕ ЖЕ ресурсы одного F — curr_cell,
    // next_cell, 6 directed edges6 от curr_node. Force-or-skip (slot уже
    // reserved кем-то → оставляем как есть, без overwrite). Симметрично
    // очищается в cleanup_used_via_prev_paths через флаг stuck_f_in_delay_.
    auto reserve_stuck_in_primitive_F = [&](uint32_t r) {
        if (robot_desires[r].empty()) {
            return;
        }
        const uint32_t f_op = robot_desires[r][0];
        const StuckFReservation res = get_stuck_f_reservation(robots[r].node, f_op);
        if (res.next_cell == 0) {
            return;
        }
        // Те же ресурсы (curr+next+edges6) на ВСЕХ слотах окна: per-depth для
        // mode 0, per-tick [0, time_slots_) для временных режимов (1 и 2).
        const uint32_t slots = (reservation_mode_ != 0)
                                       ? time_slots_
                                       : get_config().planner.epibt.depth;
        // PUSH-FIRST: stuck-F агент не коллизит — force-or-skip used_pos на всех
        // слотах (его нельзя вытолкнуть, он физически едет; занятые слоты не трогаем).
        for (uint32_t slot = 0; slot < slots; slot++) {
            if (res.curr_cell < used_pos.rows() &&
                used_pos(res.curr_cell, slot) == static_cast<uint32_t>(-1)) {
                used_pos(res.curr_cell, slot) = r;
            }
            if (res.next_cell < used_pos.rows() &&
                used_pos(res.next_cell, slot) == static_cast<uint32_t>(-1)) {
                used_pos(res.next_cell, slot) = r;
            }
            for (const uint32_t edge_id: res.edges) {
                if (edge_id == 0) {
                    continue;
                }
                if (edge_id < used_edge.rows() &&
                    used_edge(edge_id, slot) == static_cast<uint32_t>(-1)) {
                    used_edge(edge_id, slot) = r;
                }
            }
        }
    };

    // Pass 1: forced-first-action агенты — in-primitive (F/R/C) и (под
    // флагом enable_delay_handling) in_delay (W).
    // Резервируют ресурсы ПЕРВЫМИ — free агенты в Pass 2 видят их занятыми.
    // Для in-primitive: forced продолжение примитива (физически уже едет).
    // Для in_delay: forced WAIT (Simulator всё равно поставит W, но мы хотим
    // зарезервировать curr_cell, чтобы соседи не пытались туда заехать).
    // Спецветка: in_primitive FORWARD + in_delay — резервируем одни и те же
    // ресурсы одного F (curr_cell + next_cell + edges6) на всех depth, минуя
    // обычный op-based add_path (см. reserve_stuck_in_primitive_F).
    const bool delay_handling = get_config().planner.epibtx.enable_delay_handling;
    const bool freeze_committed = get_config().planner.epibtx.freeze_committed_in_primitive;
    skipped_init_.assign(robots.size(), false);
    stuck_f_in_delay_.assign(robots.size(), false);
    std::vector<bool> handled(robots.size(), false);
    for (const uint32_t r : order) {
        const bool in_prim_F = robots[r].in_forward_primitive();
        const bool in_prim_RC = robots[r].in_clockwise_rotation_primitive() ||
                                robots[r].in_counter_rotation_primitive();
        const bool in_prim = in_prim_F || in_prim_RC;
        const bool include_delay = delay_handling && robots[r].in_delay;
        if (!in_prim && !include_delay) {
            continue;
        }
        ASSERT(!robot_desires[r].empty(), 327,
               "EPIBTX: no valid initial desire for forced robot r=" + std::to_string(r));

        if (delay_handling && in_prim_F && robots[r].in_delay) {
            // desires[r] оставляем равным первому op с op[0]==F из
            // robot_desires (он отфильтрован primitive_lock'ом). get_actions
            // вернёт первое действие = F, что согласуется с физической
            // продолжительностью in-primitive F. solve() пропустит build
            // через skipped_init_ — мы не хотим, чтобы build переписал
            // desires на другой F-op с другим target.
            desires[r] = robot_desires[r][0];
            stuck_f_in_delay_[r] = true;
            skipped_init_[r] = true;
            reserve_stuck_in_primitive_F(r);
            handled[r] = true;
            continue;
        }

        bool placed = false;
        for (const uint32_t cand: robot_desires[r]) {
            desires[r] = cand;
            if (!primitive_lock_allows(robots[r], desires[r], effective_delay_prefix(r))) {
                continue;
            }
            if (get_used(r) == static_cast<uint32_t>(-1)) {
                add_path(r);
                placed = true;
                break;
            }
        }
        if (!placed) {
            skipped_init_[r] = true;
            reserve_skipped_full(r);
        } else if (freeze_committed) {
            // Закоммиченный mid-primitive агент: его op уже зарезервирован через
            // add_path; помечаем skipped_init_ → solve() его не пере-оптимизирует,
            // multi-step резерв стабилен от тика к тику. Свободные агенты в Pass 2
            // и build-цикле планируются вокруг (меньше TICK-churn).
            skipped_init_[r] = true;
        }
        handled[r] = true;
    }

    // Pass 2: free агенты — выбираем seed без конфликтов.
    for (const uint32_t r : order) {
        if (handled[r]) continue;
        ASSERT(primitive_lock_allows(robots[r], desires[r], effective_delay_prefix(r)), 329,
               "EPIBTX: free robot seed violates primitive-lock for r=" + std::to_string(r));
        if (get_used(r) == static_cast<uint32_t>(-1)) {
            add_path(r);
            continue;
        }
        bool placed = false;
        for (const uint32_t cand: robot_desires[r]) {
            desires[r] = cand;
            if (get_used(r) == static_cast<uint32_t>(-1)) {
                add_path(r);
                placed = true;
                break;
            }
        }
        if (!placed) {
            desires[r] = 0;
            skipped_init_[r] = true;
            reserve_skipped_full(r);
        }
    }
}

EPIBTX::EPIBTX(World &new_robots, TimePoint end_time, const std::vector<uint32_t> &operations,
               uint32_t threads, bool collide_enabled)
    : robots(new_robots), end_time(end_time), desires(operations),
      initial_seed_(operations), threads_(threads),
      visited(robots.size()), visited_num(robots.size()), curr_visited(robots.size()) {

    // Init-time ASSERT: пул операций обязан содержать хотя бы по одной
    // операции на каждый стартовый ActionType. Иначе primitive-lock на
    // первом же IN_FORWARD/IN_ROTATE/IN_COUNTER_ROTATE-роботе уронит ASSERT.
    {
        bool has_F = false, has_R = false, has_C = false, has_W = false;
        const auto &ops = get_operations();
        for (uint32_t i = 0; i < ops.size(); i++) {
            if (ops[i].empty()) {
                continue;
            }
            switch (ops[i][0]) {
                case ActionType::FORWARD:
                    has_F = true;
                    break;
                case ActionType::ROTATE:
                    has_R = true;
                    break;
                case ActionType::COUNTER_ROTATE:
                    has_C = true;
                    break;
                case ActionType::WAIT:
                    has_W = true;
                    break;
            }
        }
        ASSERT(has_F && has_R && has_C && has_W, 325,
               "EPIBTX: operations pool must contain at least one operation per starting action");
    }

    multi_conflict_enabled_ = get_config().planner.epibt.multi_conflict;
    bargaining_enabled_ = get_config().planner.epibtx.bargaining;
    multi_max_deps_ = get_config().planner.epibt.multi_max_deps;
    multi_max_attempts_ = get_config().planner.epibt.multi_max_attempts;

    reservation_mode_ = get_config().planner.epibtx.reservation_mode;
    if (reservation_mode_ != 0) {
        // Временная резервация (per-tick / tick-true) несовместима с depth-
        // индексным undo-журналом multi_conflict/bargaining — выключаем их.
        multi_conflict_enabled_ = false;
        bargaining_enabled_ = false;
    }

    // EPIBTX2 collision-allowance: list-модель (агенты на слоте) depth-индексна →
    // только mode 0; несовместима с undo-журналом multi_conflict/bargaining → off.
    collide_enabled_ = collide_enabled && reservation_mode_ == 0;
    if (collide_enabled_) {
        multi_conflict_enabled_ = false;
        bargaining_enabled_ = false;
        configure_collision();
    }

    init_used_pos_edge_and_order();
    init_smart_dist_dp();
    init_robot_desires();
    init_seed_desires();

    // Snapshot для будущего cleanup_used_via_prev_paths — поддерживает
    // безопасность clear() даже без промежуточного solve() (paths из
    // init_seed_desires будут корректно очищены).
    prev_node_for_cleanup_.resize(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        prev_node_for_cleanup_[r] = robots[r].node;
    }
}

EPIBTX::EPIBTX(World &new_robots, TimePoint end_time, const std::vector<uint32_t> &operations,
               const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
               const std::vector<std::vector<uint32_t>> &shared_robot_desires,
               uint32_t threads)
    : robots(new_robots), end_time(end_time), desires(operations),
      initial_seed_(operations), threads_(threads),
      visited(robots.size()), visited_num(robots.size()), curr_visited(robots.size()) {

    ASSERT(shared_smart_dist_dp.size() == robots.size(), 360,
           "EPIBTX shared-init: smart_dist_dp size mismatch");
    ASSERT(shared_robot_desires.size() == robots.size(), 361,
           "EPIBTX shared-init: robot_desires size mismatch");

    multi_conflict_enabled_ = get_config().planner.epibt.multi_conflict;
    bargaining_enabled_ = get_config().planner.epibtx.bargaining;
    multi_max_deps_ = get_config().planner.epibt.multi_max_deps;
    multi_max_attempts_ = get_config().planner.epibt.multi_max_attempts;

    reservation_mode_ = get_config().planner.epibtx.reservation_mode;
    if (reservation_mode_ != 0) {
        // Временная резервация (per-tick / tick-true) несовместима с depth-
        // индексным undo-журналом multi_conflict/bargaining — выключаем их.
        multi_conflict_enabled_ = false;
        bargaining_enabled_ = false;
    }

    init_used_pos_edge_and_order();

    smart_dist_dp = shared_smart_dist_dp;
    robot_desires = shared_robot_desires;

    init_seed_desires();

    prev_node_for_cleanup_.resize(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        prev_node_for_cleanup_[r] = robots[r].node;
    }
}


void EPIBTX::init_smart_dist_dp() {
    const uint32_t ops_size = static_cast<uint32_t>(get_operations().size());
    smart_dist_dp.resize(robots.size());
    const uint32_t n_agents = static_cast<uint32_t>(robots.size());

    // Follow-the-flow guide: берём текущий снимок guide-путей ОДИН раз (held весь
    // build) → get_smart_dist_IMPL читает его lock-free из всех build-потоков.
    // nullptr при tflow_follow=false → флагман байт-в-байт.
    tflow_follow_snap_ = get_config().planner.epibt.tflow_follow
                                 ? get_epibtx_tflow().active()
                                 : nullptr;
    if (tflow_follow_snap_) {
        tflow_off_path_cache_.assign(robots.size(), {});
    }

    // Fix C: build pos_to_robot_ для blocker-aware smart_dist (single-threaded
    // before parallel worker). Cells 1-based, index 0 = sentinel "off-grid".
    // Map::get_size() уже возвращает rows*cols+1 (включает sentinel), не +1.
    pos_to_robot_.assign(get_map().get_size(), static_cast<uint32_t>(-1));
    for (uint32_t r = 0; r < n_agents; r++) {
        const uint32_t cell = get_graph().get_pos(robots[r].node).get_pos();
        if (cell > 0 && cell < pos_to_robot_.size()) {
            pos_to_robot_[cell] = r;
        }
    }
    // Parallel chunking: каждый thread обрабатывает свой диапазон r. Чтения
    // get_operations_map / get_hm / get_graph — read-only (concurrent reads OK).
    // smart_dist_dp[r] — каждый поток пишет только в свой row, без races.
    // На iron (N=10K) даёт ~5-8× ускорение на этом цикле.
    // Локальный per-robot стор путей: строим в ЭТОМ же threaded r×op проходе
    // (validate_path/get_smart_dist_IMPL и так читают эти пути) → один проход, без
    // глобальной таблицы. Каждый поток пишет только строки своих r (disjoint) → без гонок.
    local_ops_size_ = ops_size;
    const size_t total = static_cast<size_t>(n_agents) * ops_size;
    local_op_nodes_.assign(total, Path());
    local_op_edges_.assign(total, Path());
    local_op_poses_.assign(total, Path());
    auto worker = [&](uint32_t r_start, uint32_t r_end) {
        for (uint32_t r = r_start; r < r_end; r++) {
            const uint32_t src = robots[r].node;
            const size_t base = static_cast<size_t>(r) * ops_size;
            for (uint32_t op = 0; op < ops_size; op++) {
                auto [np, ep, pp] = compute_op_paths(src, get_operations()[op]);
                local_op_nodes_[base + op] = std::move(np);
                local_op_edges_[base + op] = std::move(ep);
                local_op_poses_[base + op] = std::move(pp);
            }
            smart_dist_dp[r].assign(ops_size, 0);
            for (uint32_t desired = 0; desired < ops_size; desired++) {
                if (!validate_path(r, desired)) {
                    continue;
                }
                smart_dist_dp[r][desired] = get_smart_dist_IMPL(r, desired);
            }
        }
    };
    const uint32_t workers = std::max<uint32_t>(1u, threads_);
    const uint32_t chunk = (n_agents + workers - 1) / workers;
    launch_threads(threads_, [&](uint32_t thr) {
        const uint32_t r_start = thr * chunk;
        const uint32_t r_end = std::min<uint32_t>(r_start + chunk, n_agents);
        if (r_start < r_end) worker(r_start, r_end);
    });
}

void EPIBTX::init_robot_desires() {
    // robot_desires с primitive-lock фильтром. ASSERT раньше падал, если у
    // in-primitive робота не нашлось ни одной валидной операции — теперь
    // вместо ASSERT'а warning + fallback на WWW (op 0): Simulator всё равно
    // принудительно продолжает primitive независимо от desires.
    robot_desires.resize(robots.size());
    const uint32_t ops_size = static_cast<uint32_t>(get_operations().size());
    const uint32_t n_agents = static_cast<uint32_t>(robots.size());

    // Parallel: каждый поток обрабатывает свой диапазон r, пишет только в
    // robot_desires[r]. Чтения validate_path / primitive_lock_allows /
    // get_smart_dist — read-only. fprintf для WARN — std::fprintf на разные
    // строки thread-safe (POSIX C11), допустимое перемежение строк OK.
    // Hindrance-tiebreak (arXiv:2505.12623): вместо сорта только по smart_dist —
    // лексикографический ⟨endpoint_HM(v,g_i), hindrance, smart_dist⟩. Меняет ТОЛЬКО
    // порядок кандидатов (какой op build_impl примет первым при same-distance ничьей),
    // objective/score не трогает. default false → ветка ниже байт-в-байт flagship.
    const bool hindrance_tiebreak = get_config().planner.epibtx.hindrance_tiebreak;
    auto worker = [&](uint32_t r_start, uint32_t r_end) {
        std::vector<std::pair<int64_t, uint32_t>> steps;
        std::vector<std::tuple<uint32_t, uint32_t, int64_t, uint32_t>> tiebreak_steps;
        for (uint32_t r = r_start; r < r_end; r++) {
            robot_desires[r].clear();
            const uint32_t agent_delay_prefix = effective_delay_prefix(r);
            if (hindrance_tiebreak) {
                tiebreak_steps.clear();
                const uint32_t r_target = robots[r].target;
                for (uint32_t desired = 1; desired < ops_size; desired++) {
                    if (!validate_path(r, desired)) {
                        continue;
                    }
                    if (!primitive_lock_allows(robots[r], desired, agent_delay_prefix)) {
                        continue;
                    }
                    const uint32_t endpoint_hm = (r_target != 0)
                            ? get_hm().get(op_nodes_path(r, desired).back(), r_target)
                            : 0u;
                    const uint32_t hindrance = compute_hindrance(r, desired);
                    const int64_t smart = get_smart_dist(r, desired);
                    tiebreak_steps.emplace_back(endpoint_hm, hindrance, smart, desired);
                }
                std::stable_sort(tiebreak_steps.begin(), tiebreak_steps.end());
                for (const auto &entry: tiebreak_steps) {
                    robot_desires[r].push_back(std::get<3>(entry));
                }
            } else {
            steps.clear();
            for (uint32_t desired = 1; desired < ops_size; desired++) {
                if (!validate_path(r, desired)) {
                    continue;
                }
                if (!primitive_lock_allows(robots[r], desired, agent_delay_prefix)) {
                    continue;
                }
                const int64_t priority = get_smart_dist(r, desired);
                steps.emplace_back(priority, desired);
            }
            std::reverse(steps.begin(), steps.end());
            std::stable_sort(steps.begin(), steps.end());
            for (auto [priority, desired]: steps) {
                robot_desires[r].push_back(desired);
            }
            }

            const bool in_prim = robots[r].in_forward_primitive() ||
                                 robots[r].in_clockwise_rotation_primitive() ||
                                 robots[r].in_counter_rotation_primitive();
            if (in_prim && robot_desires[r].empty()) {
                // Rate-limit: при planner-gridlock (напр. сломанный MT-тайминг)
                // этот WARN флудит per-tick × тысячи агентов → лог раздувается до
                // гигабайт. Печатаем первые kWarnLimit, потом подавляем (поведение
                // — fallback на op 0 — не меняется). Счётчик atomic: init_robot_desires
                // параллелится по агентам.
                static std::atomic<uint64_t> midprim_warn_count{0};
                constexpr uint64_t kWarnLimit = 64;
                const uint64_t seen = midprim_warn_count.fetch_add(1, std::memory_order_relaxed);
                if (seen < kWarnLimit) {
                    LOG(PLAN, WARN, "[epibtx] WARN: robot ", r, " in mid-primitive (mp=",
                            action_to_char(robots[r].move_phase),
                            ") has no valid continuation op — fallback WWW (op 0). "
                            "Simulator forces primitive.");
                } else if (seen == kWarnLimit) {
                    LOG(PLAN, WARN, "[epibtx] WARN: mid-primitive-no-continuation flood — подавляю "
                            "дальнейшие (первые ", static_cast<unsigned long long>(kWarnLimit),
                            " показаны; вероятен planner-gridlock).");
                }
                robot_desires[r].push_back(0);
            }
            // Цикл выше начинается с desired=1, поэтому op 0 (WWW) в robot_desires
            // не попадает естественным образом. Для in_delay-агента в обычном пуле
            // достаточно других ops с op[0]==W (WWF, WW...), но если пул когда-то
            // изменится так, что таких ops не останется — этот fallback не даст
            // упасть ASSERT 327 в Pass 1 init_seed_desires.
            if (!in_prim && robots[r].in_delay && robot_desires[r].empty()) {
                robot_desires[r].push_back(0);
            }
        }
    };
    const uint32_t workers = std::max<uint32_t>(1u, threads_);
    const uint32_t chunk = (n_agents + workers - 1) / workers;
    launch_threads(threads_, [&](uint32_t thr) {
        const uint32_t r_start = thr * chunk;
        const uint32_t r_end = std::min<uint32_t>(r_start + chunk, n_agents);
        if (r_start < r_end) worker(r_start, r_end);
    });
}

uint32_t EPIBTX::effective_delay_prefix(uint32_t r) const {
    const auto &cfg_epibtx = get_config().planner.epibtx;
    if (!cfg_epibtx.delay_wait_prefix_adaptive) {
        return cfg_epibtx.delay_wait_prefix;
    }
    if (r < adaptive_delay_prefix_.size()) {
        return adaptive_delay_prefix_[r];
    }
    return 0u;
}

void EPIBTX::update_adaptive_delay_prefix() {
    const auto &cfg_epibtx = get_config().planner.epibtx;
    if (!cfg_epibtx.delay_wait_prefix_adaptive) {
        return;
    }
    const uint32_t agent_count = robots.size();
    // Персистентные векторы переживают boundary. При изменении числа агентов
    // прежние entry-тики обессмысливаются → полный сброс в sentinel (все not-tracked).
    // Running-статистика (sum/count/min/max) НЕ сбрасывается — это global-stat за прогон.
    if (delay_entry_tick_.size() != agent_count) {
        delay_entry_tick_.assign(agent_count, kDelayNotTracked);
    }
    if (adaptive_delay_prefix_.size() != agent_count) {
        adaptive_delay_prefix_.assign(agent_count, 0u);
    }

    const int now = g_epibtx_debug_tick;
    if (now < 0) {
        // Тик не проштампован (cold / non-dispatch путь): длительности неопределимы
        // → статистику не трогаем, префиксы обнуляем (baseline-поведение).
        std::fill(adaptive_delay_prefix_.begin(), adaptive_delay_prefix_.end(), 0u);
        return;
    }

    // Детект переходов in_delay: вход (запоминаем тик) / выход (сворачиваем
    // длительность в статистику). Идемпотентно на повторный вызов того же тика/
    // состава: грань детектится по delay_entry_tick_ != kDelayNotTracked.
    for (uint32_t r = 0; r < agent_count; r++) {
        const bool tracked = delay_entry_tick_[r] != kDelayNotTracked;
        if (robots[r].in_delay) {
            if (!tracked) {
                delay_entry_tick_[r] = now;
            }
        } else if (tracked) {
            const int duration = now - delay_entry_tick_[r];
            if (duration >= 0) {
                delay_duration_sum_ += static_cast<uint64_t>(duration);
                delay_duration_count_++;
                delay_duration_min_ = std::min(delay_duration_min_, duration);
                delay_duration_max_ = std::max(delay_duration_max_, duration);
            }
            delay_entry_tick_[r] = kDelayNotTracked;
        }
    }

    // Per-agent X = ceil(expected_remaining / action_cost), клампится к depth.
    // expected_remaining = max(0, avg_duration − streak): свежий delay (streak≈0)
    // → X≈ceil(avg/ac) (большой префикс, движение не резервируем); delay на исходе
    // (streak≥avg) → X=0 (движение резервируем, поедем сразу на resume). До
    // накопления статистики (count==0) avg=0 → X=0 = байт-в-байт baseline (safe).
    const uint32_t depth = get_config().planner.epibt.depth;
    const uint32_t action_cost = infer_action_cost(robots);
    const double avg_duration = delay_duration_count_ > 0
            ? static_cast<double>(delay_duration_sum_) / static_cast<double>(delay_duration_count_)
            : 0.0;
    for (uint32_t r = 0; r < agent_count; r++) {
        if (!robots[r].in_delay) {
            adaptive_delay_prefix_[r] = 0u;
            continue;
        }
        const int streak = now - delay_entry_tick_[r];
        const double expected_remaining = std::max(0.0, avg_duration - static_cast<double>(streak));
        const uint32_t raw_prefix =
                static_cast<uint32_t>(std::ceil(expected_remaining / static_cast<double>(action_cost)));
        adaptive_delay_prefix_[r] = std::min(raw_prefix, depth);
    }
}

void EPIBTX::clear(TimePoint new_end_time) {
    // Вся clear() = per-solve preprocess (чистка прошлого + построение структур ДО
    // solve-цикла) → phase_preprocess_us_ (надмножество cleanup+init_*).
    LORR_STAT(Timer preprocess_timer);
    // ВАЖНО: cleanup ДО `desires = initial_seed_`. cleanup_used_via_prev_paths
    // использует current desires (финальные post-solve) + prev_node_for_cleanup_
    // (snapshot robots[r].node на момент конца last solve, сохранён там же).
    // Caller обновил robots[*] до new tick перед вызовом clear() — поэтому
    // robots[r].node УЖЕ новый, но prev_node_for_cleanup_[r] остался старым.
    LORR_STAT(Timer cleanup_timer);
    // Tick-режим re-init'ит used_pos/used_edge целиком ниже (action_cost мог
    // измениться) → soft-cleanup по prev-путям не нужен и был бы depth-индексным.
    if (reservation_mode_ != 1) {
        cleanup_used_via_prev_paths();
    }
    // EPIBTX2: списки коллизий полностью сбрасываются между solve'ами (штраф телескопит
    // внутри одного solve; cur_score обнуляется ниже; used_pos на разрешённых не пишется).
    if (collide_enabled_) {
        collide_vlist_.clear();
        collide_elist_.clear();
    }
    LORR_STAT(phase_cleanup_us_ = cleanup_timer.get_ns() / 1000);

    end_time = new_end_time;
    cur_score = 0;
    old_score = 0;
    visited_counter = 1;
    recursion_counter = 0;
    inheritance_priority = 0;
    op_considered_run_ = 0;
    op_accepted_run_ = 0;
    op_multi_conflict_skip_run_ = 0;
    op_multi_conflict_attempt_run_ = 0;
    op_multi_conflict_resolved_run_ = 0;
    op_multi_conflict_overflow_skip_run_ = 0;
    op_multi_conflict_attempt_limit_skip_run_ = 0;

    LORR_STAT(if (op_accept_histogram_per_op_run_.size() != get_operations().size()) {
        op_accept_histogram_per_op_run_.assign(get_operations().size(), 0);
    } else {
        std::fill(op_accept_histogram_per_op_run_.begin(),
                  op_accept_histogram_per_op_run_.end(), 0);
    });
    cur_push_chain_depth_ = 0;
    cur_build_max_chain_depth_ = 0;
    max_push_chain_depth_run_ = 0;
    push_chain_depths_sum_run_ = 0;
    push_chain_count_run_ = 0;
    LORR_STAT(push_chain_depth_buckets_run_.fill(0));
    build_total_run_ = 0;
    build_accept_first_try_run_ = 0;
    build_accept_via_chain_run_ = 0;
    build_rejected_run_ = 0;
    build_timeout_run_ = 0;
    build_chain_used_ = false;
    build_timed_out_ = false;
    phase_init_smart_dist_us_ = 0;
    phase_init_robot_desires_us_ = 0;
    phase_init_seed_desires_us_ = 0;
    phase_solve_loop_us_ = 0;
    agents_with_wait_final_ = 0;
    agents_with_movement_final_ = 0;
    agents_skipped_init_final_ = 0;
    visited_num_max_run_ = 0;
    visited_num_total_run_ = 0;

    // assign() сохраняет capacity. desires возвращаем к initial_seed_ (тот же
    // seed, что был передан в ctor) — иначе init_seed_desires будет стартовать
    // с финальных значений предыдущего solve, что != cold-start ctor.
    // Operation inheritance: desires НЕ сеется унаследованным планом напрямую —
    // pre-seed резервирует пути наперёд в init_seed_desires Pass 2 → коллапс
    // (−77%, замерено). Инерция реализована как scoring-bias в get_smart_dist_IMPL
    // (тянет solve к inherited_seed_[r] БЕЗ upfront-резервации). Cold-start WWW.
    desires = initial_seed_;
    visited.assign(robots.size(), 0);
    visited_num.assign(robots.size(), 0);
    curr_visited.assign(robots.size(), 0);
    forced_first_action_override_.assign(robots.size(), -1);

    // Adaptive per-agent delay W-prefix: обновляем ДО init_robot_desires/
    // init_seed_desires (там primitive_lock_allows читает effective_delay_prefix).
    // No-op при delay_wait_prefix_adaptive=false.
    update_adaptive_delay_prefix();

    // used_pos / used_edge УЖЕ vacant (через cleanup выше). Только пересчитываем
    // order/power под новые robots[*] — без full fill assign_shape_fill.
    // Временные режимы (1/2): action_cost мог измениться между boundary, а
    // cleanup выше чистит по depth-раскладке, не по временной → полный re-init
    // (recompute order/power + assign_shape_fill под новый time_slots).
    if (reservation_mode_ != 0) {
        init_used_pos_edge_and_order();
    } else {
        recompute_order_and_power();
    }
    {
        LORR_STAT(Timer phase_timer);
        init_smart_dist_dp();
        LORR_STAT(phase_init_smart_dist_us_ = phase_timer.get_ns() / 1000);
    }
    {
        LORR_STAT(Timer phase_timer);
        init_robot_desires();
        LORR_STAT(phase_init_robot_desires_us_ = phase_timer.get_ns() / 1000);
    }
    {
        LORR_STAT(Timer phase_timer);
        init_seed_desires();
        LORR_STAT(phase_init_seed_desires_us_ = phase_timer.get_ns() / 1000);
    }

    // Snapshot для будущего cleanup. init_seed_desires выше add_path'ил paths
    // — их нужно будет очистить в next clear(). solve() позже обновит snapshot
    // под финальные post-solve nodes, но если clear() будет вызван без solve()
    // — этот snapshot гарантирует correctness.
    prev_node_for_cleanup_.resize(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        prev_node_for_cleanup_[r] = robots[r].node;
    }
    LORR_STAT(phase_preprocess_us_ = preprocess_timer.get_ns() / 1000);
}

double EPIBTX::get_score() const {
    return cur_score;
}

std::vector<uint32_t> EPIBTX::get_desires() const {
    return desires;
}

// Operation inheritance (plan inertia): вычисляет унаследованный seed ПЕРЕД solve.
// План прошлого boundary (prev_desires), сдвинутый на исполненное действие (по
// дельте pos/ori; если действие НЕ завершилось — delay/W/reject — НЕ сдвигаем),
// провалидированный primitive_lock + path. Free-fallback на 0 (WWW). Результат —
// inherited_seed_, с которого clear() стартует desires вместо WWW: планер дорешивает
// прошлый план, а не считает с нуля.
void EPIBTX::set_inherited_seed(const std::vector<uint32_t> &prev_desires,
                                const std::vector<int> &prev_loc,
                                const std::vector<int> &prev_ori,
                                int tick) {
    const uint32_t n = static_cast<uint32_t>(robots.size());
    inherited_seed_.assign(n, 0);
    if (prev_desires.size() != n || prev_loc.size() != n || prev_ori.size() != n) {
        inherited_seed_.clear();
        return;
    }
    const bool inherit_log = get_config().planner.epibtx.inherit_log;
    const bool per_agent_log = inherit_log && n <= 24;
    const auto &operations_pool = get_operations();
    auto op_to_str = [&](uint32_t idx) -> std::string {
        if (idx >= operations_pool.size()) {
            return std::string("?");
        }
        std::string s;
        for (const ActionType a: operations_pool[idx]) {
            s += action_to_char(a);
        }
        return s;
    };

    uint32_t cnt_completed = 0, cnt_movement = 0, cnt_fallback = 0;
    for (uint32_t r = 0; r < n; r++) {
        uint32_t inherited = prev_desires[r];
        if (inherited >= operations_pool.size()) {
            cnt_fallback++;
            continue;  // inherited_seed_[r] остаётся 0 (WWW)
        }
        const int curr_loc = static_cast<int>(robots[r].pos.get_pos());
        const int curr_ori = static_cast<int>(robots[r].pos.get_dir());
        const bool action_completed =
                (prev_loc[r] != curr_loc || prev_ori[r] != curr_ori);
        if (action_completed) {
            cnt_completed++;
        }
        const uint32_t prev_op = inherited;
        if (action_completed) {
            inherited = get_operation_next(inherited);
            if (inherited >= operations_pool.size()) {
                cnt_fallback++;
                continue;
            }
        }
        if (!primitive_lock_allows(robots[r], inherited, effective_delay_prefix(r))) {
            cnt_fallback++;
            if (per_agent_log) {
                LOG(PLAN, DEBUG, "[INH-SEED t=", tick, " r=", r, " prev=", op_to_str(prev_op),
                             " comp=", static_cast<int>(action_completed),
                             " shifted=", op_to_str(inherited), " FALLBACK-lock]");
            }
            continue;
        }
        const auto &poses_path = oneshot_poses_path(robots[r].node, inherited);
        if (poses_path.empty() || poses_path[0] == 0) {
            cnt_fallback++;
            if (per_agent_log) {
                LOG(PLAN, DEBUG, "[INH-SEED t=", tick, " r=", r, " prev=", op_to_str(prev_op),
                             " comp=", static_cast<int>(action_completed),
                             " shifted=", op_to_str(inherited), " FALLBACK-path]");
            }
            continue;
        }
        inherited_seed_[r] = inherited;
        cnt_movement++;
        if (per_agent_log) {
            LOG(PLAN, DEBUG, "[INH-SEED t=", tick, " r=", r, " prev=", op_to_str(prev_op),
                         " comp=", static_cast<int>(action_completed),
                         " -> seed=", op_to_str(inherited), "]");
        }
    }
    if (inherit_log) {
        LOG(PLAN, DEBUG, "[INH-SEED-AGG t=", tick, " n=", n, " completed=", cnt_completed,
                     " movement_seed=", cnt_movement, " fallback_WWW=", cnt_fallback, "]");
    }
}

// Диагностика (LORR_EPIBTX_INHERIT_LOG): после solve — сколько агентов с
// movement-seed'ом СОХРАНИЛИ его (desires[r] == inherited_seed_[r]) vs пере-решено.
// Низкий kept% = инерция вымывается build'ом (solve пере-оптимизирует по smart_dist).
void EPIBTX::log_inherit_kept(int tick) const {
    const bool inherit_log = get_config().planner.epibtx.inherit_log;
    if (!inherit_log || inherited_seed_.size() != robots.size()) {
        return;
    }
    uint32_t seeded = 0, kept = 0;
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (inherited_seed_[r] == 0) {
            continue;  // не было movement-seed'а (WWW)
        }
        seeded++;
        if (r < desires.size() && desires[r] == inherited_seed_[r]) {
            kept++;
        }
    }
    LOG(PLAN, DEBUG, "[INH-KEPT t=", tick, " seeded=", seeded, " kept=", kept, " (",
                 (seeded ? 100.0 * static_cast<double>(kept) / static_cast<double>(seeded) : 0.0),
                 "%)]");
}

std::vector<ActionType> EPIBTX::get_actions() const {
    std::vector<ActionType> answer(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (r < forced_first_action_override_.size() &&
                forced_first_action_override_[r] >= 0) {
            answer[r] = static_cast<ActionType>(forced_first_action_override_[r]);
        } else {
            const auto &op = get_operations()[desires[r]];
            answer[r] = op[0];
        }
    }
    return answer;
}

std::vector<std::vector<ActionType>> EPIBTX::get_action_horizon() const {
    auto out = expand_desires_to_action_horizon(desires);
    for (uint32_t r = 0; r < robots.size() && r < out.size(); r++) {
        if (r < forced_first_action_override_.size() &&
                forced_first_action_override_[r] >= 0 && !out[r].empty()) {
            out[r][0] = static_cast<ActionType>(forced_first_action_override_[r]);
        }
    }
    // EPIBTX2 emit-safe-prefix: усекаем горизонт до строгого бесколлизионного
    // префикса [0, collide_from_depth_). На depth>=collide_from_depth_ резервации
    // коллизионны (count-модель) → если их заэмитить, staged-хвост reject'нётся
    // симулятором. Префикс [0, K) строгий (single-owner) → исполняется без коллизий,
    // а relaxation хвоста уже отработал на этапе поиска (больше движений закоммичено).
    if (collide_enabled_ && collide_emit_safe_ && collide_from_depth_ >= 1) {
        const uint32_t depth = get_config().planner.epibt.depth;
        if (collide_from_depth_ < depth) {
            for (auto &acts: out) {
                if (acts.size() > collide_from_depth_) {
                    acts.resize(collide_from_depth_);
                }
            }
        }
    }
    // Tick-true оконные ожидания (mode 2, leadw>1): резервация моделирует каждый
    // ведущий W как leadw_ticks тиков — исполнение обязано совпасть, иначе F
    // стартует раньше зарезервированного окна. Разворачиваем каждый ведущий W
    // горизонта в leadw_ticks staged-W (Simulator потребляет W за один move).
    // Одиночный W (WWW-оп, operation_depth==0) не трогаем — движения нет.
    if (reservation_mode_ == 2 && ticktrue_leadw_ticks_ > 1) {
        for (auto &acts: out) {
            if (acts.size() < 2 || acts[0] != ActionType::WAIT) {
                continue;
            }
            size_t lead_count = 0;
            while (lead_count < acts.size() && acts[lead_count] == ActionType::WAIT) {
                lead_count++;
            }
            if (lead_count >= acts.size()) {
                continue;
            }
            std::vector<ActionType> expanded;
            expanded.reserve(lead_count * ticktrue_leadw_ticks_ + acts.size() - lead_count);
            expanded.insert(expanded.end(), lead_count * ticktrue_leadw_ticks_,
                            ActionType::WAIT);
            expanded.insert(expanded.end(), acts.begin() + static_cast<long>(lead_count),
                            acts.end());
            acts = std::move(expanded);
        }
    }
    return out;
}

} // namespace straple
