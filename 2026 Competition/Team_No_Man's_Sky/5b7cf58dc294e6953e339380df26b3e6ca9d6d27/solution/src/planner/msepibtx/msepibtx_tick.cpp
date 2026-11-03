#include <planner/msepibtx/msepibtx_tick.hpp>

#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/map.hpp>
#include <planner/epibt/deadlock_force_rotate.hpp>
#include <planner/epibt/operations_map.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numeric>
#include <string>


namespace straple {
namespace {

[[nodiscard]] bool opsel_stats_enabled() {
    static bool inited = false;
    static bool enabled = false;
    if (!inited) {
        inited = true;
        const char *p = std::getenv("LORR_STRAPLE_OP_SELECT_STATS");
        enabled = (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
    }
    return enabled;
}

void log_opsel_stats_if_enabled(uint64_t run_considered, uint64_t run_accepted, uint64_t run_multi_skip) {
    if (!opsel_stats_enabled()) {
        return;
    }

    static uint64_t cum_considered = 0;
    static uint64_t cum_accepted = 0;
    static uint64_t cum_multi_skip = 0;

    cum_considered += run_considered;
    cum_accepted += run_accepted;
    cum_multi_skip += run_multi_skip;

    const double run_avg = (run_accepted > 0) ? static_cast<double>(run_considered) / static_cast<double>(run_accepted) : 0.0;
    const double run_skip_rate =
            (run_considered > 0) ? static_cast<double>(run_multi_skip) / static_cast<double>(run_considered) : 0.0;
    const double cum_avg = (cum_accepted > 0) ? static_cast<double>(cum_considered) / static_cast<double>(cum_accepted) : 0.0;
    const double cum_skip_rate =
            (cum_considered > 0) ? static_cast<double>(cum_multi_skip) / static_cast<double>(cum_considered) : 0.0;

    LOG(PLAN, DEBUG, "[straple_opsel_stats] planner=MSEPIBTX_TICK",
        " run_considered=", run_considered,
        " run_accepted=", run_accepted,
        " run_multi_conflict_skip=", run_multi_skip,
        " run_avg_considered_per_accept=", run_avg,
        " run_multi_conflict_skip_rate=", run_skip_rate,
        " cum_considered=", cum_considered,
        " cum_accepted=", cum_accepted,
        " cum_multi_conflict_skip=", cum_multi_skip,
        " cum_avg_considered_per_accept=", cum_avg,
        " cum_multi_conflict_skip_rate=", cum_skip_rate);
}

// Per-tick walk operation: для desired-операции, начатой на макро-шаге `step`
// от вершины start_node, итерирует по всем (pos, tick) и (edge, tick),
// которые EPIBTX_TICK-семантика резервирует. Адаптация
// EPIBTX_TICK::for_each_reservation для multi-step контекста: base_tick =
// step * action_cost. С обрезанием по time_slots_total (D6 граница окна).
//
// Hot-path оптимизации:
//   - pos==0 фильтрация выполнена прямо здесь, callbacks вызываются только
//     для валидных cells/edges (экономит inline-call + branch для каждого
//     off-graph slot).
//   - early-return когда next_pos == 0 (operations_map гарантирует
//     all-zeros при off-graph; нет смысла обходить остальные depth).
//   - prev_pos кешируется через rolling assignment между iterations.
//   - get_forward_edges ссылка взята один раз per depth, цикл по 6 edges
//     unrolled-friendly (фиксированный размер).
template <class VertexFn, class EdgeFn>
void for_each_reservation_at_step(uint32_t start_node, uint32_t desired,
                                  uint32_t step, uint32_t action_cost,
                                  uint32_t time_slots_total,
                                  VertexFn &&vertex_fn, EdgeFn &&edge_fn) {
    const auto &op = get_operations()[desired];
    const auto &nodes_path = oneshot_nodes_path(start_node, desired);
    const auto &poses_path = oneshot_poses_path(start_node, desired);

    const uint32_t op_len = get_config().planner.epibt.depth;
    const uint32_t base_tick = step * action_cost;

    // start_node гарантированно != 0 (validate_path / concept_node инвариант).
    uint32_t prev_node = start_node;
    uint32_t prev_pos = get_graph().get_pos(prev_node).get_pos();

    uint32_t inner_base = base_tick;

    for (uint32_t d = 0; d < op_len; d++, inner_base += action_cost) {
        const uint32_t next_pos = poses_path[d];
        const uint32_t inner_last = inner_base + action_cost - 1;
        if (inner_last >= time_slots_total) {
            return;
        }

        const ActionType a = op[d];

        if (a == ActionType::FORWARD) {
            // vertex prev на тиках [inner_base, inner_last - 1] (если Δ ≥ 2),
            // либо inner_base при Δ=1 (degenerate). prev_pos гарантированно
            // != 0 на первой iter (start_node valid); на последующих может
            // быть 0 если off-graph произошёл depth назад — но тогда
            // operations_map даёт all-zeros и мы early-выйдем ниже.
            if (prev_pos != 0) {
                if (action_cost >= 2) {
                    for (uint32_t k = inner_base; k < inner_last; k++) {
                        vertex_fn(prev_pos, k);
                    }
                } else {
                    vertex_fn(prev_pos, inner_base);
                }
            }
            // vertex next на inner_last. При prev_pos == next_pos
            // (off-graph/edge case) не дублируем — same robot, same vertex.
            if (next_pos != 0 && next_pos != prev_pos) {
                vertex_fn(next_pos, inner_last);
            }
            // 6 directed edges от prev_node на inner_last. Если prev_node=0
            // (off-graph state) — forward_edges не валиден, пропускаем.
            if (prev_node != 0) {
                const std::array<uint32_t, 6> &dir_edges =
                        get_graph().get_forward_edges(prev_node);
                for (const uint32_t edge_id: dir_edges) {
                    if (edge_id != 0) {
                        edge_fn(edge_id, inner_last);
                    }
                }
            }
        } else if (prev_pos != 0) {
            // R / C / W: vertex prev на всё окно [inner_base, inner_last].
            for (uint32_t k = inner_base; k <= inner_last; k++) {
                vertex_fn(prev_pos, k);
            }
        }

        // Early-out: operations_map возвращает all-zeros если path
        // обрывается off-graph; следующие depth ничего не зарезервируют.
        if (next_pos == 0) {
            return;
        }

        prev_node = nodes_path[d];
        prev_pos = next_pos;
    }
}

// One-depth helper: бронирует/снимает броню одного primitive-action на тиках
// [base_tick, base_tick + action_cost - 1]. Аналог одной итерации
// for_each_reservation_at_step. Используется в run_tail_phase для selective
// head-snip (action[0] на текущем step) и tail-shelf-add (action[op_len-1]
// на (step+op_len)).
template <class VertexFn, class EdgeFn>
void for_each_reservation_at_depth(uint32_t prev_node, uint32_t next_pos,
                                   ActionType action, uint32_t base_tick,
                                   uint32_t action_cost,
                                   uint32_t time_slots_total,
                                   VertexFn &&vertex_fn, EdgeFn &&edge_fn) {
    const uint32_t inner_last = base_tick + action_cost - 1;
    if (inner_last >= time_slots_total) {
        return;
    }
    const uint32_t prev_pos =
            (prev_node != 0) ? get_graph().get_pos(prev_node).get_pos() : 0;

    if (action == ActionType::FORWARD) {
        if (action_cost >= 2) {
            for (uint32_t k = base_tick; k < inner_last; k++) {
                vertex_fn(prev_pos, k);
            }
        } else {
            vertex_fn(prev_pos, base_tick);
        }
        if (next_pos != prev_pos) {
            vertex_fn(next_pos, inner_last);
        }
        if (prev_node != 0) {
            const std::array<uint32_t, 6> &dir_edges =
                    get_graph().get_forward_edges(prev_node);
            for (const uint32_t edge_id: dir_edges) {
                if (edge_id == 0) {
                    continue;
                }
                edge_fn(edge_id, inner_last);
            }
        }
    } else {
        // R / C / W
        for (uint32_t k = base_tick; k <= inner_last; k++) {
            vertex_fn(prev_pos, k);
        }
    }
}

} // namespace

bool MSEPIBTX_TICK::primitive_lock_allows(const Robot &robot, uint32_t desired) {
    const auto &op = get_operations()[desired];
    if (op.empty()) {
        return false;
    }
    const ActionType first = op[0];
    if (!robot.in_forward_primitive() &&
        !robot.in_clockwise_rotation_primitive() &&
        !robot.in_counter_rotation_primitive()) {
        return true;
    }
    if (robot.in_forward_primitive()) {
        return first == ActionType::FORWARD;
    }
    if (robot.in_clockwise_rotation_primitive()) {
        return first == ActionType::ROTATE;
    }
    return first == ActionType::COUNTER_ROTATE;
}

bool MSEPIBTX_TICK::validate_path(uint32_t r, uint32_t desired, uint32_t step) const {
    ASSERT(r < robots.size(), 510, "invalid r");
    ASSERT(desired < get_operations().size(), 511, "invalid desired");
    ASSERT(step < min_plan_steps, 512, "invalid step");
    const uint32_t node = concept_node[r][step];
    return oneshot_poses_path(node, desired)[0] > 0;
}

uint32_t MSEPIBTX_TICK::infer_action_cost() const {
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

uint32_t MSEPIBTX_TICK::get_used(uint32_t r, uint32_t step) const {
    ASSERT(step < min_plan_steps, 513, "invalid step");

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

    // Helper уже фильтрует pos==0; range-проверки делаем один раз тут
    // через debug ASSERT'ы, hot-path callback — без проверок.
    for_each_reservation_at_step(
            concept_node[r][step], desired_op[r][step],
            step, action_cost_, time_slots_total_,
            [&](uint32_t pos, uint32_t tick) {
                if (answer == static_cast<uint32_t>(-2)) {
                    return;
                }
                register_occ(used_pos[pos][tick]);
            },
            [&](uint32_t edge, uint32_t tick) {
                if (answer == static_cast<uint32_t>(-2)) {
                    return;
                }
                register_occ(used_edge[edge][tick]);
            });

    return answer;
}

int64_t MSEPIBTX_TICK::get_smart_dist_IMPL(uint32_t r, uint32_t desired, uint32_t step) const {
    if (robots[r].is_disable()) {
        return desired;
    }

    const auto &path = oneshot_nodes_path(concept_node[r][step], desired);

    const uint32_t target = concept_target[r][step];

    int64_t dist = get_hm().get(path.back(), target);
    dist += get_config().planner.epibt.depth;
    for (uint32_t d = 0; d < get_config().planner.epibt.depth; d++) {
        if (get_graph().get_pos(path[d]).get_pos() == target) {
            dist = d;
            break;
        }
    }
    dist = dist * static_cast<int64_t>(get_operations().size()) - desired;
    return dist;
}

bool MSEPIBTX_TICK::is_task_finished_at_step(uint32_t r, uint32_t step) const {
    ASSERT(r < robots.size(), 518, "invalid r");
    ASSERT(step < min_plan_steps, 519, "invalid step");
    const auto &targets_seq = robots[r].targets;
    if (targets_seq.empty()) {
        return false;
    }
    return concept_target_idx[r][step] >= targets_seq.size();
}

int64_t MSEPIBTX_TICK::get_smart_dist(uint32_t r, uint32_t desired) const {
    return smart_dist_dp[r][desired];
}

void MSEPIBTX_TICK::update_score(uint32_t r, uint32_t desired, int sign) {
    const int64_t diff = get_smart_dist(r, 0) - get_smart_dist(r, desired);
    cur_score += sign * diff * robot_power[r];
}

void MSEPIBTX_TICK::add_path(uint32_t r, uint32_t step) {
    ASSERT(r < robots.size(), 520, "invalid r");
    ASSERT(desired_op[r][step] < get_operations().size(), 521, "invalid desired");
    ASSERT(step < min_plan_steps, 522, "invalid step");

    const uint32_t desired = desired_op[r][step];
    const uint32_t start_node = concept_node[r][step];
    const auto &op = get_operations()[desired];
    const auto &poses_path = oneshot_poses_path(start_node, desired);

    const uint32_t op_len = get_config().planner.epibt.depth;

    // Helper фильтрует pos==0; ASSERT на ownership остаётся (catch double-add).
    for_each_reservation_at_step(
            start_node, desired, step, action_cost_, time_slots_total_,
            [&](uint32_t pos, uint32_t tick) {
                ASSERT(used_pos[pos][tick] == static_cast<uint32_t>(-1), 525,
                       "MSEPIBTX_TICK::add_path: pos already used");
                used_pos[pos][tick] = r;
            },
            [&](uint32_t edge, uint32_t tick) {
                ASSERT(used_edge[edge][tick] == static_cast<uint32_t>(-1), 528,
                       "MSEPIBTX_TICK::add_path: edge already used");
                used_edge[edge][tick] = r;
            });

    // agent_horizon[r][step + d] = op[d] для тех d, где path не обрывается
    // off-graph и где макро-шаг ещё в пределах горизонта окна. Это нужно
    // bridge'у для get_action_horizon. Размерность agent_horizon — по
    // макро-шагам (min_plan_steps), не по тикам.
    for (uint32_t d = 0; d < op_len; d++) {
        const uint32_t plan_step = step + d;
        if (plan_step >= agent_horizon[r].size()) {
            break;
        }
        const uint32_t inner_last = step * action_cost_ + d * action_cost_ + action_cost_ - 1;
        if (inner_last >= time_slots_total_) {
            break;
        }
        if (poses_path[d] != 0) {
            agent_horizon[r][plan_step] = op[d];
        } else {
            agent_horizon[r][plan_step] = ActionType::WAIT;
        }
    }

    update_score(r, desired, +1);

    agent_active_step[r] = static_cast<int64_t>(step);
}

void MSEPIBTX_TICK::remove_path(uint32_t r, uint32_t step) {
    ASSERT(r < robots.size(), 529, "invalid r");
    ASSERT(desired_op[r][step] < get_operations().size(), 530, "invalid desired");
    ASSERT(step < min_plan_steps, 531, "invalid step");

    const uint32_t desired = desired_op[r][step];
    const uint32_t start_node = concept_node[r][step];

    const uint32_t op_len = get_config().planner.epibt.depth;

    // Helper фильтрует pos==0; ASSERT на ownership остаётся.
    for_each_reservation_at_step(
            start_node, desired, step, action_cost_, time_slots_total_,
            [&](uint32_t pos, uint32_t tick) {
                ASSERT(used_pos[pos][tick] == r, 534,
                       "MSEPIBTX_TICK::remove_path: pos not owned by r");
                used_pos[pos][tick] = static_cast<uint32_t>(-1);
            },
            [&](uint32_t edge, uint32_t tick) {
                ASSERT(used_edge[edge][tick] == r, 537,
                       "MSEPIBTX_TICK::remove_path: edge not owned by r");
                used_edge[edge][tick] = static_cast<uint32_t>(-1);
            });

    for (uint32_t d = 0; d < op_len; d++) {
        const uint32_t plan_step = step + d;
        if (plan_step >= agent_horizon[r].size()) {
            break;
        }
        agent_horizon[r][plan_step] = ActionType::WAIT;
    }

    update_score(r, desired, -1);

    agent_active_step[r] = -1;
}

MSEPIBTX_TICK::RetType MSEPIBTX_TICK::build_impl(uint32_t r, uint32_t step) {
    if (recursion_counter % 4 == 0 && get_now() >= end_time) {
        return RetType::REJECTED;
    }

    if (visited[r] != visited_counter) {
        visited_num[r] = 0;
    }
    visited_num[r]++;
    visited[r] = visited_counter;
    curr_visited[r] = visited_counter;

    const uint32_t old_desired = desired_op[r][step];
    for (const uint32_t desired: robot_desires[r]) {
        op_considered_run_++;
        desired_op[r][step] = desired;
        const uint32_t to_r = get_used(r, step);
        if (to_r == static_cast<uint32_t>(-1)) {
            op_accepted_run_++;
            add_path(r, step);
            return RetType::ACCEPTED;
        } else if (to_r == static_cast<uint32_t>(-2)) {
            op_multi_conflict_skip_run_++;
        } else {
            ASSERT(to_r < robots.size(), 538, "invalid to_r: " + std::to_string(to_r));

            // skipped_init_ guard (как в EPIBTX_TICK): не пытаемся inheritance
            // через агента, чьи seed-броны были force-расставлены без collision
            // check — иначе remove_path упадёт в ASSERT 534/537.
            if (to_r < skipped_init_.size() && skipped_init_[to_r]) {
                continue;
            }

            if (curr_visited[to_r] == visited_counter ||
                (visited[to_r] == visited_counter && visited_num[to_r] >= get_config().planner.epibt.revisit) ||
                robots[to_r].priority <= inheritance_priority) {
                continue;
            }

            // Inheritance корректно только если у to_r окно ВЛАДЕЕТ именно
            // step-индексом step (как в MSEPIBTX::build_impl, см. FIX-1).
            if (agent_active_step[to_r] != static_cast<int64_t>(step)) {
                continue;
            }

            remove_path(to_r, step);
            add_path(r, step);

            recursion_counter++;
            const RetType res = build_impl(to_r, step);
            if (res == RetType::ACCEPTED) {
                return res;
            } else if (res == RetType::REJECTED) {
                remove_path(r, step);
                add_path(to_r, step);
                desired_op[r][step] = old_desired;
                return res;
            }

            remove_path(r, step);
            add_path(to_r, step);
        }
    }

    desired_op[r][step] = old_desired;
    curr_visited[r] = 0;
    return RetType::FAILED;
}

void MSEPIBTX_TICK::build(uint32_t r, uint32_t step) {
    recursion_counter = 0;
    inheritance_priority = robots[r].priority;

    if (step < plan_stats_.build_attempted.size()) {
        plan_stats_.build_attempted[step]++;
    }

    // Если у агента нет активного окна на этом step (например после
    // tail-phase conflict-skip, который сбросил active_step в -1 и desired
    // в 0), пробуем найти валидный путь без preliminary remove_path —
    // снимать нечего. build_impl попробует добавить add_path первого
    // валидного desired; если не нашёл, агент остаётся с agent_horizon=WAIT.
    if (agent_active_step[r] != static_cast<int64_t>(step)) {
        const RetType res = build_impl(r, step);
        if (res == RetType::ACCEPTED) {
            if (step < plan_stats_.build_accepted.size()) {
                plan_stats_.build_accepted[step]++;
            }
            if (r < per_agent_accepts_.size()) {
                per_agent_accepts_[r]++;
            }
        } else if (step < plan_stats_.build_failed.size()) {
            plan_stats_.build_failed[step]++;
        }
        return;
    }

    remove_path(r, step);
    const RetType res = build_impl(r, step);
    if (res != RetType::ACCEPTED) {
        add_path(r, step);
        if (step < plan_stats_.build_failed.size()) {
            plan_stats_.build_failed[step]++;
        }
    } else {
        if (step < plan_stats_.build_accepted.size()) {
            plan_stats_.build_accepted[step]++;
        }
        if (r < per_agent_accepts_.size()) {
            per_agent_accepts_[r]++;
        }
    }
}

void MSEPIBTX_TICK::on_step_after_build(uint32_t /*step*/) {
}

void MSEPIBTX_TICK::init_used_pos_edge_and_order() {
    {
        order.resize(robots.size());
        std::iota(order.begin(), order.end(), 0);
        std::stable_sort(order.begin(), order.end(), [&](uint32_t lhs, uint32_t rhs) {
            return robots[lhs].priority < robots[rhs].priority;
        });

        std::vector<int32_t> weight(robots.size());

        for (uint32_t i = 0; i < robots.size(); i++) {
            weight[order[i]] = i;
        }
        const int32_t max_weight = robots.size() + 1;

        robot_power.resize(robots.size());
        for (uint32_t r = 0; r < robots.size(); r++) {
            double power = (max_weight - weight[r]) * 1.0 / max_weight;
            if (robots[r].is_disable()) {
                power = 0;
            }
            power = power * power;
            robot_power[r] = power;
        }

        std::stable_sort(order.begin(), order.end(), [&](uint32_t lhs, uint32_t rhs) {
            return std::tie(robot_power[lhs], lhs) > std::tie(robot_power[rhs], rhs);
        });
    }

    action_cost_ = infer_action_cost();
    const uint32_t op_len = get_config().planner.epibt.depth;
    time_slots_total_ = (min_plan_steps + op_len) * action_cost_;

    {
        const std::vector<uint32_t> value(time_slots_total_, static_cast<uint32_t>(-1));
        used_pos.assign(get_map().get_size(), value);
        used_edge.assign(get_graph().get_directed_edges_size(), value);

        agent_horizon.assign(robots.size(),
                             std::vector<ActionType>(min_plan_steps + op_len, ActionType::WAIT));
    }
    agent_active_step.assign(robots.size(), -1);

    concept_node.assign(robots.size(), std::vector<uint32_t>(min_plan_steps, 0));
    for (uint32_t r = 0; r < robots.size(); r++) {
        concept_node[r][0] = robots[r].node;
    }

    concept_target.assign(robots.size(), std::vector<uint32_t>(min_plan_steps, 0));
    concept_target_idx.assign(robots.size(), std::vector<uint32_t>(min_plan_steps, 0));
    for (uint32_t r = 0; r < robots.size(); r++) {
        concept_target_idx[r][0] = 0;
        if (!robots[r].targets.empty()) {
            concept_target[r][0] = robots[r].targets[0];
        } else {
            concept_target[r][0] = robots[r].target;
        }
    }
}

void MSEPIBTX_TICK::init_seed_desires() {
    // Force-reserve helper: per-tick reservation для skipped агентов, БЕЗ
    // ASSERT'ов и БЕЗ обновления agent_horizon / agent_active_step. Это
    // важно:
    //   1. Если slot уже занят кем-то — оставляем как есть (partial
    //      reservation допустима).
    //   2. agent_horizon для skipped остаётся WAIT на всех шагах — иначе
    //      executor может попытаться выполнить F-action из force-reserved
    //      пути, который ведёт через занятую cell или в obstacle,
    //      приводя к "agent cell is obstacle" ассерту в симуляторе.
    //   3. agent_active_step остаётся -1 — иначе run_build_phase вызовет
    //      build(r, step), а тот remove_path, который упадёт в ASSERT
    //      534 на тех тиках, которые мы НЕ зарезервировали (partial
    //      reservation).
    // Параллель к EPIBTX_TICK::reserve_skipped_full (epibtx_tick.cpp:417-442).
    auto reserve_skipped_full = [&](uint32_t r) {
        const uint32_t desired = desired_op[r][0];
        const uint32_t start_node = concept_node[r][0];
        for_each_reservation_at_step(
                start_node, desired, 0, action_cost_, time_slots_total_,
                [&](uint32_t pos, uint32_t tick) {
                    if (pos == 0 || pos >= used_pos.size()) {
                        return;
                    }
                    if (tick >= used_pos[pos].size()) {
                        return;
                    }
                    if (used_pos[pos][tick] == static_cast<uint32_t>(-1)) {
                        used_pos[pos][tick] = r;
                    }
                },
                [&](uint32_t edge, uint32_t tick) {
                    if (edge >= used_edge.size()) {
                        return;
                    }
                    if (tick >= used_edge[edge].size()) {
                        return;
                    }
                    if (used_edge[edge][tick] == static_cast<uint32_t>(-1)) {
                        used_edge[edge][tick] = r;
                    }
                });
    };

    skipped_init_.assign(robots.size(), false);

    // Two-pass init (как в EPIBTX_TICK::init_seed_desires): сначала агенты в
    // primitive-lock'е (нужны strict primitive_lock_allows и реальный
    // collision check), потом freely-агенты.
    std::vector<bool> handled(robots.size(), false);
    for (const uint32_t r: order) {
        if (!robots[r].in_forward_primitive() &&
            !robots[r].in_clockwise_rotation_primitive() &&
            !robots[r].in_counter_rotation_primitive()) {
            continue;
        }
        ASSERT(!robot_desires[r].empty(), 539,
               "MSEPIBTX_TICK: no valid initial desire for in-primitive robot r=" +
                       std::to_string(r));
        bool placed = false;
        for (const uint32_t cand: robot_desires[r]) {
            desired_op[r][0] = cand;
            if (!primitive_lock_allows(robots[r], desired_op[r][0])) {
                continue;
            }
            if (get_used(r, 0) == static_cast<uint32_t>(-1)) {
                add_path(r, 0);
                placed = true;
                break;
            }
        }
        if (!placed) {
            skipped_init_[r] = true;
            reserve_skipped_full(r);
        }
        handled[r] = true;
    }

    for (const uint32_t r: order) {
        if (handled[r]) {
            continue;
        }
        // Для freely-агента в operations[r] от bridge — это уже какой-то
        // valid desire; primitive_lock тривиально выполнен.
        if (!primitive_lock_allows(robots[r], desired_op[r][0])) {
            // Маловероятный edge-case (bridge должен прислать valid).
            ASSERT(!robot_desires[r].empty(), 540,
                   "MSEPIBTX_TICK: free robot has empty robot_desires r=" +
                           std::to_string(r));
            desired_op[r][0] = robot_desires[r][0];
        }
        if (get_used(r, 0) == static_cast<uint32_t>(-1)) {
            add_path(r, 0);
            continue;
        }
        bool placed = false;
        for (const uint32_t cand: robot_desires[r]) {
            desired_op[r][0] = cand;
            if (get_used(r, 0) == static_cast<uint32_t>(-1)) {
                add_path(r, 0);
                placed = true;
                break;
            }
        }
        if (!placed) {
            desired_op[r][0] = 0;
            skipped_init_[r] = true;
            reserve_skipped_full(r);
        }
    }
}

MSEPIBTX_TICK::MSEPIBTX_TICK(Robots &new_robots, TimePoint end_time_arg,
                             const std::vector<uint32_t> &operations,
                             uint32_t min_plan_steps_arg)
    : robots(new_robots), end_time(end_time_arg), min_plan_steps(min_plan_steps_arg),
      visited(robots.size()), visited_num(robots.size()), curr_visited(robots.size()) {

    ASSERT(min_plan_steps >= 1, 541, "MSEPIBTX_TICK: min_plan_steps must be >= 1");
    ASSERT(operations.size() == robots.size(), 542,
           "MSEPIBTX_TICK: operations.size() must equal robots.size()");

    desired_op.assign(robots.size(), std::vector<uint32_t>(min_plan_steps, 0));
    for (uint32_t r = 0; r < robots.size(); r++) {
        desired_op[r][0] = operations[r];
    }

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
        ASSERT(has_F && has_R && has_C && has_W, 543,
               "MSEPIBTX_TICK: operations pool must contain at least one operation per starting action");
    }

    init_used_pos_edge_and_order();

    // PlanStats init (нулевой cost если env LORR_STRAPLE_PLAN_STATS=0).
    plan_stats_.init("MSEPIBTX_TICK", static_cast<uint32_t>(robots.size()),
                     min_plan_steps, get_config().planner.epibt.depth, action_cost_);
    per_agent_accepts_.assign(robots.size(), 0);
    initial_agent_nodes_.resize(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        initial_agent_nodes_[r] = robots[r].node;
    }

    {
        smart_dist_dp.resize(robots.size(), std::vector<int64_t>(get_operations().size()));

        for (uint32_t r = 0; r < robots.size(); r++) {
            for (uint32_t desired = 0; desired < get_operations().size(); desired++) {
                if (!validate_path(r, desired, 0)) {
                    smart_dist_dp[r][desired] = static_cast<int64_t>(get_operations().size());
                    continue;
                }
                smart_dist_dp[r][desired] = get_smart_dist_IMPL(r, desired, 0);
            }
        }
    }

    {
        robot_desires.resize(robots.size());

        for (uint32_t r = 0; r < robots.size(); r++) {
            std::vector<std::pair<int64_t, uint32_t>> steps;
            for (uint32_t desired = 1; desired < get_operations().size(); desired++) {
                if (!validate_path(r, desired, 0)) {
                    continue;
                }
                if (!primitive_lock_allows(robots[r], desired)) {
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

            const bool in_prim = robots[r].in_forward_primitive() ||
                                 robots[r].in_clockwise_rotation_primitive() ||
                                 robots[r].in_counter_rotation_primitive();
            if (in_prim && robot_desires[r].empty()) {
                // Mid-primitive робот без валидной continuation-операции на
                // PREDICTED-состоянии STEP-воркера → раньше ASSERT 544 abort'ил
                // воркер (segfault). EPIBTX (epibtx.cpp:2895) делает fallback на
                // op 0 (WWW), Simulator форсит примитив. Зеркалим.
                LOG(PLAN, TRACE, "[msepibtx_tick] mid-primitive robot ", r, " (mp=",
                    action_to_char(robots[r].move_phase),
                    ") no valid continuation — fallback op 0 (WWW)");
                robot_desires[r].push_back(0);
            }
        }
    }

    init_seed_desires();
}

void MSEPIBTX_TICK::reset_run_stats() {
    op_considered_run_ = 0;
    op_accepted_run_ = 0;
    op_multi_conflict_skip_run_ = 0;
}

void MSEPIBTX_TICK::prepare_step(uint32_t step) {
    if (step > 0) {
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (is_task_finished_at_step(r, step)) {
                continue;
            }
            for (uint32_t op_id = 0; op_id < get_operations().size(); op_id++) {
                if (!validate_path(r, op_id, step)) {
                    smart_dist_dp[r][op_id] =
                            static_cast<int64_t>(get_operations().size());
                    continue;
                }
                smart_dist_dp[r][op_id] = get_smart_dist_IMPL(r, op_id, step);
            }

            std::vector<std::pair<int64_t, uint32_t>> sorted_desires;
            sorted_desires.reserve(get_operations().size());
            for (uint32_t op_id = 1; op_id < get_operations().size(); op_id++) {
                if (!validate_path(r, op_id, step)) {
                    continue;
                }
                sorted_desires.emplace_back(get_smart_dist(r, op_id), op_id);
            }
            std::reverse(sorted_desires.begin(), sorted_desires.end());
            std::stable_sort(sorted_desires.begin(), sorted_desires.end());
            robot_desires[r].clear();
            for (const auto &item: sorted_desires) {
                robot_desires[r].push_back(item.second);
            }
        }
    }

    visited_counter++;
    for (uint32_t r = 0; r < robots.size(); r++) {
        visited[r] = 0;
        curr_visited[r] = 0;
    }
}

bool MSEPIBTX_TICK::run_build_phase(uint32_t step) {
    bool time_out = false;
    for (const uint32_t r: order) {
        if (get_now() >= end_time) {
            time_out = true;
            break;
        }
        if (visited[r] != visited_counter) {
            if (is_task_finished_at_step(r, step)) {
                visited[r] = visited_counter;
                if (step < plan_stats_.build_finished_skip.size()) {
                    plan_stats_.build_finished_skip[step]++;
                }
                continue;
            }
            // skipped_init_ агенты не имеют чистого окна (force-reservation
            // partial, без collision check). build вызовет remove_path, который
            // упадёт в ASSERT на тиках, не принадлежащих r. Пропускаем —
            // agent_horizon у них уже WAIT (по умолчанию), что симулятору ОК.
            if (skipped_init_[r]) {
                visited[r] = visited_counter;
                if (step < plan_stats_.build_skipped_init.size()) {
                    plan_stats_.build_skipped_init[step]++;
                }
                continue;
            }
            build(r, step);
        }
    }
    return !time_out;
}

void MSEPIBTX_TICK::run_tail_phase(uint32_t step) {
    // Selective head-snip + tail-shelf-add (как MSEPIBTX::run_tail_phase, но
    // в per-tick model). Снимаем броню head-action (op[0]) на тиках
    // [step*Δ, step*Δ+Δ-1] и добавляем броню tail-action (shifted_op[op_len-1])
    // на тиках [(step+op_len)*Δ, (step+op_len)*Δ+Δ-1]. Средние действия
    // [step+1..step+op_len-1] остаются — после shift через get_operation_next
    // (ABC→BCW) shifted_op[d] == old_op[d+1], значит броня уже корректна.
    //
    // task_done case: full remove_path (старый подход) + восстановление
    // agent_horizon[r][step]. Tail off-graph case: тоже full remove. Conflict
    // на tail-shelf — soft-skip (агент остаётся без активного окна, build на
    // step+1 даст ему шанс).
    const uint32_t op_len = get_config().planner.epibt.depth;
    const uint32_t base_tick = step * action_cost_;
    const uint32_t tail_step = step + op_len;
    const uint32_t tail_base_tick = tail_step * action_cost_;

    for (uint32_t r = 0; r < robots.size(); r++) {
        // skipped_init_ агенты не имеют чистого окна (force-резервированы
        // без collision check) — пропускаем shift, оставляем concept на
        // месте. Они ничего не ломают: их брони просто остаются на тиках
        // [0, op_len*Δ), а на step+1 build их пропустит через
        // is_task_finished_at_step==false + visited тривиально (inheritance
        // в них и так блокирован skipped_init_ guard в build_impl).
        if (skipped_init_[r]) {
            concept_node[r][step + 1] = concept_node[r][step];
            concept_target_idx[r][step + 1] = concept_target_idx[r][step];
            concept_target[r][step + 1] = concept_target[r][step];
            if (step < plan_stats_.tail_off_graph.size()) {
                plan_stats_.tail_off_graph[step]++;
            }
            continue;
        }

        // Если агент уже завершил задачу к началу этого шага — он "выключен"
        // и не имеет активного окна. Просто протаскиваем done-состояние
        // в step+1, без сдвига desired/concept (как в MSEPIBTX).
        if (is_task_finished_at_step(r, step)) {
            concept_node[r][step + 1] = concept_node[r][step];
            concept_target_idx[r][step + 1] = concept_target_idx[r][step];
            concept_target[r][step + 1] = concept_target[r][step];
            if (step < plan_stats_.tail_task_done.size()) {
                plan_stats_.tail_task_done[step]++;
            }
            continue;
        }

        const uint32_t op_used = desired_op[r][step];
        const auto &old_nodes_path =
                oneshot_nodes_path(concept_node[r][step], op_used);
        const auto &old_poses_path =
                oneshot_poses_path(concept_node[r][step], op_used);
        const auto &op_used_actions = get_operations()[op_used];

        // Сохраняем head-action агента ПЕРЕД remove_path — иначе remove
        // обнулит agent_horizon[r][step] в WAIT, и DEFAULT executor's
        // staged_actions начнёт со shifted-op (что приведёт к выполнению
        // F-в-obstacle для агента, который должен был сначала R/W). В
        // оригинальном MSEPIBTX::run_tail_phase это работает потому, что
        // там делается selective head-snip без обнуления agent_horizon.
        const ActionType saved_head_action =
                (old_poses_path[0] != 0) ? op_used_actions[0] : ActionType::WAIT;

        const uint32_t new_concept = old_nodes_path[0];
        if (new_concept == 0) {
            // off-graph: окно r «зависает» (как в MSEPIBTX). Снимаем уже
            // положенные брони — иначе на step+1 add_path упадёт в ASSERT 524.
            // concept_node[r][step+1] остаётся 0, что приведёт к
            // validate_path=false для всех op на step+1 → агент получит no-op.
            if (agent_active_step[r] == static_cast<int64_t>(step)) {
                remove_path(r, step);
                agent_horizon[r][step] = saved_head_action;
            }
            concept_target_idx[r][step + 1] = concept_target_idx[r][step];
            concept_target[r][step + 1] = concept_target[r][step];
            if (step < plan_stats_.tail_off_graph.size()) {
                plan_stats_.tail_off_graph[step]++;
            }
            continue;
        }

        // Продвижение цели: если new_concept приходится на текущий
        // waypoint, переключаемся на следующий.
        uint32_t new_target_idx = concept_target_idx[r][step];
        const auto &targets_seq = robots[r].targets;
        if (!targets_seq.empty() && new_target_idx < targets_seq.size()) {
            const uint32_t cur_pos = get_graph().get_pos(new_concept).get_pos();
            if (cur_pos == concept_target[r][step]) {
                new_target_idx++;
            }
        }
        const bool task_done_at_next =
                !targets_seq.empty() && new_target_idx >= targets_seq.size();

        concept_target_idx[r][step + 1] = new_target_idx;
        if (!targets_seq.empty()) {
            if (task_done_at_next) {
                concept_target[r][step + 1] = 0;
            } else {
                concept_target[r][step + 1] = targets_seq[new_target_idx];
            }
        } else {
            concept_target[r][step + 1] = concept_target[r][step];
        }

        if (task_done_at_next) {
            // Задача завершена: full remove + восстановим head в horizon.
            // Дёшево, так как этот путь — terminal.
            if (agent_active_step[r] == static_cast<int64_t>(step)) {
                remove_path(r, step);
            }
            agent_horizon[r][step] = saved_head_action;
            concept_node[r][step + 1] = new_concept;
            desired_op[r][step + 1] = 0;
            agent_active_step[r] = -1;
            if (step < plan_stats_.tail_task_done.size()) {
                plan_stats_.tail_task_done[step]++;
            }
            continue;
        }

        // Selective head-snip: снимаем броню первого действия old_op[0] на
        // тиках [base_tick, base_tick + Δ - 1]. Все остальные брони
        // [base_tick + Δ, base_tick + op_len*Δ - 1] остаются и автоматически
        // соответствуют shifted_op[0..op_len-2] (т.к. ABC → BCW).
        if (agent_active_step[r] == static_cast<int64_t>(step)) {
            const uint32_t prev_node_head = concept_node[r][step];
            const uint32_t next_pos_head = old_poses_path[0];
            const ActionType head_action = op_used_actions[0];

            for_each_reservation_at_depth(
                    prev_node_head, next_pos_head, head_action, base_tick,
                    action_cost_, time_slots_total_,
                    [&](uint32_t pos, uint32_t tick) {
                        if (pos == 0) return;
                        ASSERT(used_pos[pos][tick] == r, 560,
                               "MSEPIBTX_TICK::tail head-snip: pos not owned by r");
                        used_pos[pos][tick] = static_cast<uint32_t>(-1);
                    },
                    [&](uint32_t edge, uint32_t tick) {
                        ASSERT(used_edge[edge][tick] == r, 561,
                               "MSEPIBTX_TICK::tail head-snip: edge not owned by r");
                        used_edge[edge][tick] = static_cast<uint32_t>(-1);
                    });
        }
        // agent_horizon[r][step] уже = saved_head_action (op_used[0]) — это
        // действие, которое executor выполнит как первое в плане. Не трогаем.

        concept_node[r][step + 1] = new_concept;

        const uint32_t shifted_op = get_operation_next(op_used);
        const auto &shifted_op_actions = get_operations()[shifted_op];
        desired_op[r][step + 1] = shifted_op;

        // Tail-shelf-add: добавляем броню shifted_op[op_len-1] на тиках
        // [tail_base_tick, tail_base_tick + Δ - 1].
        if (tail_base_tick + action_cost_ - 1 >= time_slots_total_) {
            // Tail вне окна (op_len==min_plan_steps edge case): окно r
            // обрезано, ничего больше не добавляем. agent_horizon[r][tail_step]
            // не трогаем (default WAIT).
            agent_active_step[r] = static_cast<int64_t>(step + 1);
            if (step < plan_stats_.tail_normal.size()) {
                plan_stats_.tail_normal[step]++;
            }
            continue;
        }

        const auto &shifted_nodes_path =
                oneshot_nodes_path(new_concept, shifted_op);
        const auto &shifted_poses_path =
                oneshot_poses_path(new_concept, shifted_op);

        const uint32_t tail_depth = op_len - 1;
        const uint32_t tail_pos = shifted_poses_path[tail_depth];
        const uint32_t tail_prev_node =
                (tail_depth >= 1) ? shifted_nodes_path[tail_depth - 1] : new_concept;

        if (tail_pos == 0 || tail_prev_node == 0) {
            // Tail off-graph (path обрывается на shifted_op last action).
            // Не добавляем брони. agent_horizon[r][tail_step] = WAIT.
            agent_horizon[r][tail_step] = ActionType::WAIT;
            agent_active_step[r] = static_cast<int64_t>(step + 1);
            if (step < plan_stats_.tail_normal.size()) {
                plan_stats_.tail_normal[step]++;
            }
            continue;
        }

        const ActionType tail_action = shifted_op_actions[tail_depth];

        // Conflict check: walk tail reservation, проверим все слоты.
        bool conflict = false;
        for_each_reservation_at_depth(
                tail_prev_node, tail_pos, tail_action, tail_base_tick,
                action_cost_, time_slots_total_,
                [&](uint32_t pos, uint32_t tick) {
                    if (conflict || pos == 0) return;
                    if (used_pos[pos][tick] != static_cast<uint32_t>(-1) &&
                        used_pos[pos][tick] != r) {
                        conflict = true;
                    }
                },
                [&](uint32_t edge, uint32_t tick) {
                    if (conflict) return;
                    if (used_edge[edge][tick] != static_cast<uint32_t>(-1) &&
                        used_edge[edge][tick] != r) {
                        conflict = true;
                    }
                });

        if (conflict) {
            // Конфликт по tail-shelf: не добавляем. agent_active_step
            // переходит на step+1, но без свежих броней tail. Это значит
            // окно r фактически становится короче на одну depth (только
            // [step+1, step+op_len-1] активно через старые брони). На
            // step+1 build не сделает remove_path (т.к. agent_active_step
            // уже = step+1, но броней неполных — это может конфликтовать с
            // assert remove_path). Чтобы избежать — soft-skip: оставляем
            // active_step = -1 и desired = 0, как раньше.
            desired_op[r][step + 1] = 0;
            agent_active_step[r] = -1;
            // ★ Дополнительно надо снять оставшиеся брони от старого окна
            // (тики [base_tick + Δ, base_tick + op_len*Δ - 1]), иначе они
            // лежат бесхозно. Делаем full remove — но active_step = -1
            // не подходит для remove_path. Делаем raw cleanup.
            // Walk inner depths 1..op_len-1 of old op:
            uint32_t prev_node_clean = old_nodes_path[0];
            for (uint32_t d = 1; d < op_len; d++) {
                const uint32_t inner_base = base_tick + d * action_cost_;
                const uint32_t inner_last = inner_base + action_cost_ - 1;
                if (inner_last >= time_slots_total_) break;
                const uint32_t to_pos = old_poses_path[d];
                const uint32_t to_node = old_nodes_path[d];
                const ActionType a = op_used_actions[d];
                for_each_reservation_at_depth(
                        prev_node_clean, to_pos, a, inner_base, action_cost_,
                        time_slots_total_,
                        [&](uint32_t pos, uint32_t tick) {
                            if (pos == 0) return;
                            if (used_pos[pos][tick] == r) {
                                used_pos[pos][tick] = static_cast<uint32_t>(-1);
                            }
                        },
                        [&](uint32_t edge, uint32_t tick) {
                            if (used_edge[edge][tick] == r) {
                                used_edge[edge][tick] = static_cast<uint32_t>(-1);
                            }
                        });
                if (step + d < agent_horizon[r].size()) {
                    agent_horizon[r][step + d] = ActionType::WAIT;
                }
                prev_node_clean = to_node;
            }
            if (step < plan_stats_.tail_conflict_skip.size()) {
                plan_stats_.tail_conflict_skip[step]++;
            }
            continue;
        }

        // Add tail-shelf reservation.
        for_each_reservation_at_depth(
                tail_prev_node, tail_pos, tail_action, tail_base_tick,
                action_cost_, time_slots_total_,
                [&](uint32_t pos, uint32_t tick) {
                    if (pos == 0) return;
                    ASSERT(used_pos[pos][tick] == static_cast<uint32_t>(-1), 562,
                           "MSEPIBTX_TICK::tail-add: pos already used");
                    used_pos[pos][tick] = r;
                },
                [&](uint32_t edge, uint32_t tick) {
                    ASSERT(used_edge[edge][tick] == static_cast<uint32_t>(-1), 563,
                           "MSEPIBTX_TICK::tail-add: edge already used");
                    used_edge[edge][tick] = r;
                });
        if (tail_step < agent_horizon[r].size()) {
            agent_horizon[r][tail_step] = tail_action;
        }
        agent_active_step[r] = static_cast<int64_t>(step + 1);

        if (step < plan_stats_.tail_normal.size()) {
            plan_stats_.tail_normal[step]++;
        }
    }
}

void MSEPIBTX_TICK::finalize_run_stats() const {
    log_opsel_stats_if_enabled(op_considered_run_, op_accepted_run_, op_multi_conflict_skip_run_);
}

namespace {
DeadlockForceState &msepibtx_tick_deadlock_state() {
    static DeadlockForceState inst;
    return inst;
}
} // namespace

void MSEPIBTX_TICK::solve() {
    reset_run_stats();
    uint32_t completed = 0;
    bool timed_out = false;
    for (uint32_t step = 0; step < min_plan_steps; step++) {
        prepare_step(step);
        if (!run_build_phase(step)) {
            timed_out = true;
            break;
        }
        on_step_after_build(step);
        completed = step + 1;
        if (get_now() >= end_time) {
            timed_out = true;
            break;
        }
        if (step + 1 >= min_plan_steps) {
            break;
        }
        run_tail_phase(step);
    }
    finalize_run_stats();

    if (plan_stats_enabled()) {
        plan_stats_.solve_steps_completed = completed;
        plan_stats_.solve_timed_out = timed_out;
        uint32_t skipped_n = 0;
        for (bool b: skipped_init_) {
            if (b) skipped_n++;
        }
        plan_stats_.skipped_init_count = skipped_n;
        plan_stats_.tally_action_distribution(agent_horizon, initial_agent_nodes_);
        plan_stats_.tally_stuck_agents(per_agent_accepts_);
        plan_stats_.log_if_enabled();
    }

    // Idea 8 (TD): deadlock detection + force-rotate.
    {
        std::vector<ActionType> first_actions(robots.size(), ActionType::WAIT);
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (!agent_horizon[r].empty()) {
                first_actions[r] = agent_horizon[r][0];
            }
        }
        const auto decision = compute_deadlock_force_rotate(
                robots, first_actions, msepibtx_tick_deadlock_state());
        if (decision.forced_agent != static_cast<uint32_t>(-1)) {
            const uint32_t r = decision.forced_agent;
            if (r < agent_horizon.size() && !agent_horizon[r].empty()) {
                agent_horizon[r][0] = decision.chosen_action;
            }
        }
    }
}

double MSEPIBTX_TICK::get_score() const {
    return cur_score;
}

std::vector<uint32_t> MSEPIBTX_TICK::get_desires() const {
    std::vector<uint32_t> result(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        result[r] = desired_op[r][0];
    }
    return result;
}

std::vector<std::vector<ActionType>> MSEPIBTX_TICK::get_action_horizon() const {
    return agent_horizon;
}

uint32_t MSEPIBTX_TICK::get_min_plan_steps() const {
    return min_plan_steps;
}

} // namespace straple
