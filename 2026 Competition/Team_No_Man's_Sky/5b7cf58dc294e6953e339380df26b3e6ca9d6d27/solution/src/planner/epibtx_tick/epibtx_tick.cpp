#include <planner/epibtx_tick/epibtx_tick.hpp>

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
#include <functional>
#include <iostream>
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

    LOG(PLAN, DEBUG, "[straple_opsel_stats] planner=EPIBTX_TICK",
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

} // namespace

bool EPIBTX_TICK::primitive_lock_allows(const Robot &robot, uint32_t desired) {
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

bool EPIBTX_TICK::validate_path(uint32_t r, uint32_t desired) const {
    ASSERT(r < robots.size(), 410, "invalid r");
    ASSERT(desired < get_operations().size(), 411, "invalid desired");
    const uint32_t node = robots[r].node;
    return oneshot_poses_path(node, desired)[0] > 0;
}

uint32_t EPIBTX_TICK::infer_action_cost() const {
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

namespace {

// Per-tick reservation iteration: walks `desired`'s path тика-по-тика и для
// каждого slot вызывает callback'и для vertex/edge resources, которые
// EPIBTX_TICK резервирует.
//
//   F (prev → next), длительностью Δ:
//     vertex prev на slots [base, base+Δ-2]    (Δ ≥ 2)
//     vertex next на slot base+Δ-1
//     6 directed edges (forward_edges) на slot base+Δ-1
//   F при Δ=1 (degenerate): prev и next оба на slot base, edges на base.
//   R / C / W: vertex prev на slots [base, base+Δ-1].
//
// NB: исторически Δ_d = action_cost для всех d (НЕ зависит от primitive_progress).
// На бумаге это «over-reservation» для in-progress агентов (агент с count=9/10
// резервирует prev на 10 тиков вместо 1). Но это сейф против ActionModel
// sweep-collision: реальный simulator считает агента занимающим cell на весь
// action_cost (sweep box overlap'ит prev и next весь тик). Сокращение Δ_0 на
// бенче (2026-05-11) дало catastrophic regress (-40% simple_6) — реверт.
template <class VertexFn, class EdgeFn>
void for_each_reservation(const Robots &robots, uint32_t r, uint32_t base_op,
                          uint32_t wait_pos, uint32_t wait_dur,
                          uint32_t action_cost, uint32_t time_slots,
                          VertexFn &&vertex_fn, EdgeFn &&edge_fn) {
    const auto &op = get_operations()[base_op];
    const auto &nodes_path = oneshot_nodes_path(robots[r].node, base_op);
    const auto &poses_path = oneshot_poses_path(robots[r].node, base_op);

    uint32_t prev_node = robots[r].node;
    uint32_t prev_pos = get_graph().get_pos(prev_node).get_pos();

    const uint32_t depth = get_config().planner.epibt.depth;
    // Param-wait: cumulative_wait — накопленный тиковый сдвиг от
    // вставленного WAIT. wait_dur == 0 → блок не входит, cumulative_wait ≡ 0,
    // base ≡ d × action_cost (байт-в-байт fixed-tick EPIBTX_TICK).
    uint32_t cumulative_wait = 0;
    for (uint32_t d = 0; d < depth; d++) {
        if (wait_dur > 0 && d == wait_pos) {
            // Удерживаем prev_pos лишние wait_dur × action_cost тиков, затем
            // сдвигаем base всех последующих ходов на ту же величину.
            const uint32_t whold = wait_dur * action_cost;
            const uint32_t wbase = d * action_cost + cumulative_wait;
            for (uint32_t k = 0; k < whold; k++) {
                const uint32_t slot = wbase + k;
                if (slot >= time_slots) {
                    return;
                }
                vertex_fn(prev_pos, slot);
            }
            cumulative_wait += whold;
        }

        const uint32_t next_pos = poses_path[d];
        const uint32_t next_node = nodes_path[d];
        const ActionType a = op[d];
        const uint32_t base = d * action_cost + cumulative_wait;
        const uint32_t last_slot = base + action_cost - 1;
        if (last_slot >= time_slots) {
            return;
        }

        if (a == ActionType::FORWARD) {
            // vertex prev на [base, last_slot - 1] (если Δ ≥ 2), либо base
            // при Δ=1 (degenerate).
            if (action_cost >= 2) {
                for (uint32_t k = base; k < last_slot; k++) {
                    vertex_fn(prev_pos, k);
                }
            } else {
                vertex_fn(prev_pos, base);
            }
            // vertex next на last_slot. При prev_pos == next_pos (стенка/edge
            // case) не дублируем — same robot, same vertex.
            if (next_pos != prev_pos) {
                vertex_fn(next_pos, last_slot);
            }
            // 6 directed edges от prev_node на last_slot.
            const std::array<uint32_t, 6> &dir_edges = get_graph().get_forward_edges(prev_node);
            for (const uint32_t edge_id : dir_edges) {
                if (edge_id == 0) {
                    continue;
                }
                edge_fn(edge_id, last_slot);
            }
        } else {
            // R / C / W: vertex prev на всё окно [base, last_slot].
            for (uint32_t k = base; k <= last_slot; k++) {
                vertex_fn(prev_pos, k);
            }
        }

        prev_node = next_node;
        prev_pos = next_pos;
    }
}

} // namespace

EPIBTX_TICK::WaitParam EPIBTX_TICK::resolve_op(uint32_t desired) const {
    if (desired < num_real_ops_) {
        return WaitParam{desired, 0, 0};
    }
    const uint32_t idx = desired - num_real_ops_;
    ASSERT(idx < wait_params_.size(), 441,
           "EPIBTX_TICK::resolve_op: invalid virtual op id " + std::to_string(desired));
    return wait_params_[idx];
}

uint32_t EPIBTX_TICK::get_used(uint32_t r) const {
    uint32_t answer = static_cast<uint32_t>(-1);
    const WaitParam wp = resolve_op(desires[r]);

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

    for_each_reservation(
            robots, r, wp.base_op, wp.wait_pos, wp.wait_dur, action_cost_, time_slots_,
            [&](uint32_t pos, uint32_t slot) {
                if (answer == static_cast<uint32_t>(-2)) {
                    return;
                }
                if (pos == 0) {
                    return;
                }
                ASSERT(pos < used_pos.size(), 412, "invalid pos");
                ASSERT(slot < used_pos[pos].size(), 413, "invalid slot");
                register_occ(used_pos[pos][slot]);
            },
            [&](uint32_t edge, uint32_t slot) {
                if (answer == static_cast<uint32_t>(-2)) {
                    return;
                }
                ASSERT(edge < used_edge.size(), 414, "invalid edge");
                ASSERT(slot < used_edge[edge].size(), 415, "invalid slot");
                register_occ(used_edge[edge][slot]);
            });

    return answer;
}

int64_t EPIBTX_TICK::get_smart_dist_IMPL(uint32_t r, uint32_t desired) const {
    if (robots[r].is_disable()) {
        return desired;
    }

    const auto &path = oneshot_nodes_path(robots[r].node, desired);

    const uint32_t target = robots[r].target;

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

int64_t EPIBTX_TICK::get_smart_dist(uint32_t r, uint32_t desired) const {
    // Виртуальный (param-wait) op имеет ту же цель, что base_op (вставленный WAIT
    // лишь сдвигает тики, не меняет конечную клетку) → та же smart_dist.
    return smart_dist_dp[r][resolve_op(desired).base_op];
}

void EPIBTX_TICK::update_score(uint32_t r, uint32_t desired, int sign) {
    const int64_t diff = get_smart_dist(r, 0) - get_smart_dist(r, desired);
    cur_score += sign * diff * robot_power[r];
}

void EPIBTX_TICK::add_path(uint32_t r) {
    ASSERT(r < robots.size(), 416, "invalid r");
    ASSERT(desires[r] < num_real_ops_ + wait_params_.size(), 417, "invalid desired");

    const WaitParam wp = resolve_op(desires[r]);
    for_each_reservation(
            robots, r, wp.base_op, wp.wait_pos, wp.wait_dur, action_cost_, time_slots_,
            [&](uint32_t pos, uint32_t slot) {
                if (pos == 0) {
                    return;
                }
                ASSERT(pos < used_pos.size(), 418, "invalid pos");
                ASSERT(slot < used_pos[pos].size(), 419, "invalid slot");
                ASSERT(used_pos[pos][slot] == static_cast<uint32_t>(-1), 420,
                       "EPIBTX_TICK::add_path: pos already used");
                used_pos[pos][slot] = r;
            },
            [&](uint32_t edge, uint32_t slot) {
                ASSERT(edge < used_edge.size(), 421, "invalid edge");
                ASSERT(slot < used_edge[edge].size(), 422, "invalid slot");
                ASSERT(used_edge[edge][slot] == static_cast<uint32_t>(-1), 423,
                       "EPIBTX_TICK::add_path: edge already used");
                used_edge[edge][slot] = r;
            });

    update_score(r, desires[r], +1);
}

void EPIBTX_TICK::remove_path(uint32_t r) {
    ASSERT(r < robots.size(), 424, "invalid r");
    ASSERT(desires[r] < num_real_ops_ + wait_params_.size(), 425, "invalid desired");

    const WaitParam wp = resolve_op(desires[r]);
    for_each_reservation(
            robots, r, wp.base_op, wp.wait_pos, wp.wait_dur, action_cost_, time_slots_,
            [&](uint32_t pos, uint32_t slot) {
                if (pos == 0) {
                    return;
                }
                ASSERT(pos < used_pos.size(), 426, "invalid pos");
                ASSERT(slot < used_pos[pos].size(), 427, "invalid slot");
                ASSERT(used_pos[pos][slot] == r, 428,
                       "EPIBTX_TICK::remove_path: pos not owned by r");
                used_pos[pos][slot] = static_cast<uint32_t>(-1);
            },
            [&](uint32_t edge, uint32_t slot) {
                ASSERT(edge < used_edge.size(), 429, "invalid edge");
                ASSERT(slot < used_edge[edge].size(), 430, "invalid slot");
                ASSERT(used_edge[edge][slot] == r, 431,
                       "EPIBTX_TICK::remove_path: edge not owned by r");
                used_edge[edge][slot] = static_cast<uint32_t>(-1);
            });

    update_score(r, desires[r], -1);
}

EPIBTX_TICK::RetType EPIBTX_TICK::build_impl(uint32_t r) {
    if (recursion_counter % 4 == 0 && get_now() >= end_time) {
        return RetType::REJECTED;
    }

    if (visited[r] != visited_counter) {
        visited_num[r] = 0;
    }
    visited_num[r]++;
    visited[r] = visited_counter;
    curr_visited[r] = visited_counter;

    const uint32_t old_desired = desires[r];
    for (const uint32_t desired : robot_desires[r]) {
        op_considered_run_++;
        desires[r] = desired;
        const uint32_t to_r = get_used(r);
        if (to_r == static_cast<uint32_t>(-1)) {
            op_accepted_run_++;
            add_path(r);
            return RetType::ACCEPTED;
        } else if (to_r == static_cast<uint32_t>(-2)) {
            op_multi_conflict_skip_run_++;
        } else {
            ASSERT(to_r < robots.size(), 432, "invalid to_r: " + std::to_string(to_r));

            if (to_r < skipped_init_.size() && skipped_init_[to_r]) {
                continue;
            }

            if (curr_visited[to_r] == visited_counter ||
                (visited[to_r] == visited_counter && visited_num[to_r] >= get_config().planner.epibt.revisit) ||
                robots[to_r].priority <= inheritance_priority) {
                continue;
            }

            remove_path(to_r);
            add_path(r);

            recursion_counter++;
            const RetType res = build_impl(to_r);
            if (res == RetType::ACCEPTED) {
                return res;
            } else if (res == RetType::REJECTED) {
                remove_path(r);
                add_path(to_r);
                desires[r] = old_desired;
                return res;
            }

            remove_path(r);
            add_path(to_r);
        }
    }

    desires[r] = old_desired;
    curr_visited[r] = 0;
    return RetType::FAILED;
}

void EPIBTX_TICK::build(uint32_t r) {
    recursion_counter = 0;
    inheritance_priority = robots[r].priority;
    old_score = cur_score;
    remove_path(r);
    if (build_impl(r) != RetType::ACCEPTED) {
        add_path(r);
    }
}

void EPIBTX_TICK::init_used_pos_edge_and_order() {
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
        const int32_t max_weight = static_cast<int32_t>(robots.size()) + 1;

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
    time_slots_ = (get_config().planner.epibt.depth + wait_cap_) * action_cost_;

    {
        const std::vector<uint32_t> value(time_slots_, static_cast<uint32_t>(-1));
        used_pos.assign(get_map().get_size(), value);
        used_edge.assign(get_graph().get_directed_edges_size(), value);
    }
}

void EPIBTX_TICK::init_seed_desires() {
    // Force-or-skip helper: full per-tick reservation for skipped agents,
    // без ASSERT'ов. Если slot уже занят кем-то, оставляем как есть.
    auto reserve_skipped_full = [&](uint32_t r) {
        const WaitParam wp = resolve_op(desires[r]);
        for_each_reservation(
                robots, r, wp.base_op, wp.wait_pos, wp.wait_dur, action_cost_, time_slots_,
                [&](uint32_t pos, uint32_t slot) {
                    if (pos == 0 || pos >= used_pos.size()) {
                        return;
                    }
                    if (slot >= used_pos[pos].size()) {
                        return;
                    }
                    if (used_pos[pos][slot] == static_cast<uint32_t>(-1)) {
                        used_pos[pos][slot] = r;
                    }
                },
                [&](uint32_t edge, uint32_t slot) {
                    if (edge >= used_edge.size()) {
                        return;
                    }
                    if (slot >= used_edge[edge].size()) {
                        return;
                    }
                    if (used_edge[edge][slot] == static_cast<uint32_t>(-1)) {
                        used_edge[edge][slot] = r;
                    }
                });
    };

    skipped_init_.assign(robots.size(), false);
    std::vector<bool> handled(robots.size(), false);
    for (const uint32_t r : order) {
        if (!robots[r].in_forward_primitive() &&
            !robots[r].in_clockwise_rotation_primitive() &&
            !robots[r].in_counter_rotation_primitive()) {
            continue;
        }
        ASSERT(!robot_desires[r].empty(), 433,
               "EPIBTX_TICK: no valid initial desire for in-primitive robot r=" + std::to_string(r));
        bool placed = false;
        for (const uint32_t cand : robot_desires[r]) {
            // Seed in-primitive агентов только реальными op: виртуальные (param-wait)
            // не имеют смысла для mid-primitive lock и сломали бы primitive_lock_allows
            // (get_operations()[virtual_id] = OOB). build/LNS перебирают virtual сами.
            if (cand >= num_real_ops_) {
                continue;
            }
            desires[r] = cand;
            if (!primitive_lock_allows(robots[r], desires[r])) {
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
        }
        handled[r] = true;
    }

    for (const uint32_t r : order) {
        if (handled[r]) {
            continue;
        }
        ASSERT(primitive_lock_allows(robots[r], desires[r]), 434,
               "EPIBTX_TICK: free robot seed violates primitive-lock for r=" + std::to_string(r));
        if (get_used(r) == static_cast<uint32_t>(-1)) {
            add_path(r);
            continue;
        }
        bool placed = false;
        for (const uint32_t cand : robot_desires[r]) {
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

void EPIBTX_TICK::build_param_wait_candidates() {
    if (wait_cap_ == 0) {
        return;
    }
    const uint32_t depth = get_config().planner.epibt.depth;

    // Глобальная таблица виртуальных op: base_op ∈ [1, num_real_ops_),
    // wait_pos ∈ [0, depth), wait_dur ∈ [1, wait_cap_]. Порядок фиксирован →
    // virtual_id = num_real_ops_ + ((base_op-1)*depth + wait_pos)*wait_cap_ + (wait_dur-1).
    wait_params_.clear();
    if (num_real_ops_ > 1) {
        wait_params_.reserve(static_cast<size_t>(num_real_ops_ - 1) * depth * wait_cap_);
    }
    for (uint32_t base_op = 1; base_op < num_real_ops_; base_op++) {
        for (uint32_t wait_pos = 0; wait_pos < depth; wait_pos++) {
            for (uint32_t wait_dur = 1; wait_dur <= wait_cap_; wait_dur++) {
                wait_params_.push_back(WaitParam{base_op, wait_pos, wait_dur});
            }
        }
    }

    // Расширяем robot_desires: после каждого реального op идут его wait-варианты
    // (best-first: чистый op пробуется раньше → wait вставляется лишь при
    // конфликте; цель та же, score не меняется). op 0 (WWW) не расширяем.
    for (uint32_t r = 0; r < robots.size(); r++) {
        std::vector<uint32_t> expanded;
        expanded.reserve(robot_desires[r].size() * (1 + static_cast<size_t>(depth) * wait_cap_));
        for (const uint32_t o : robot_desires[r]) {
            expanded.push_back(o);
            if (o == 0 || o >= num_real_ops_) {
                continue;
            }
            for (uint32_t wait_pos = 0; wait_pos < depth; wait_pos++) {
                for (uint32_t wait_dur = 1; wait_dur <= wait_cap_; wait_dur++) {
                    const uint32_t vid = num_real_ops_ +
                            ((o - 1) * depth + wait_pos) * wait_cap_ + (wait_dur - 1);
                    expanded.push_back(vid);
                }
            }
        }
        robot_desires[r] = std::move(expanded);
    }
}

EPIBTX_TICK::EPIBTX_TICK(Robots &new_robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                          uint32_t wait_cap)
    : robots(new_robots), end_time(end_time), desires(operations),
      visited(robots.size()), visited_num(robots.size()), curr_visited(robots.size()) {

    num_real_ops_ = static_cast<uint32_t>(get_operations().size());
    wait_cap_ = wait_cap;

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
        ASSERT(has_F && has_R && has_C && has_W, 435,
               "EPIBTX_TICK: operations pool must contain at least one operation per starting action");
    }

    init_used_pos_edge_and_order();

    {
        smart_dist_dp.resize(robots.size(), std::vector<int64_t>(get_operations().size()));

        for (uint32_t r = 0; r < robots.size(); r++) {
            for (uint32_t desired = 0; desired < get_operations().size(); desired++) {
                if (!validate_path(r, desired)) {
                    continue;
                }
                smart_dist_dp[r][desired] = get_smart_dist_IMPL(r, desired);
            }
        }
    }

    {
        robot_desires.resize(robots.size());

        for (uint32_t r = 0; r < robots.size(); r++) {
            std::vector<std::pair<int64_t, uint32_t>> steps;
            for (uint32_t desired = 1; desired < get_operations().size(); desired++) {
                if (!validate_path(r, desired)) {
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
            for (auto [priority, desired] : steps) {
                robot_desires[r].push_back(desired);
            }

            const bool in_prim = robots[r].in_forward_primitive() ||
                                 robots[r].in_clockwise_rotation_primitive() ||
                                 robots[r].in_counter_rotation_primitive();
            if (in_prim && robot_desires[r].empty()) {
                // Mid-primitive робот без валидной continuation-операции на
                // PREDICTED-состоянии STEP-воркера → раньше ASSERT 436 abort'ил
                // воркер (segfault). EPIBTX (epibtx.cpp:2895) делает fallback на
                // op 0 (WWW), Simulator форсит примитив. Зеркалим.
                LOG(PLAN, TRACE, "[epibtx_tick] mid-primitive robot ", r, " (mp=",
                    action_to_char(robots[r].move_phase),
                    ") no valid continuation — fallback op 0 (WWW)");
                robot_desires[r].push_back(0);
            }
        }
    }

    build_param_wait_candidates();

    init_seed_desires();
}

EPIBTX_TICK::EPIBTX_TICK(Robots &new_robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                          const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
                          const std::vector<std::vector<uint32_t>> &shared_robot_desires)
    : robots(new_robots), end_time(end_time), desires(operations),
      visited(robots.size()), visited_num(robots.size()), curr_visited(robots.size()) {

    ASSERT(shared_smart_dist_dp.size() == robots.size(), 437,
           "EPIBTX_TICK shared-init: smart_dist_dp size mismatch");
    ASSERT(shared_robot_desires.size() == robots.size(), 438,
           "EPIBTX_TICK shared-init: robot_desires size mismatch");

    // Shared-init не делает param-wait (wait_cap_ == 0); num_real_ops_ нужен
    // resolve_op, чтобы все desires трактовались как реальные op-id.
    num_real_ops_ = static_cast<uint32_t>(get_operations().size());

    init_used_pos_edge_and_order();

    smart_dist_dp = shared_smart_dist_dp;
    robot_desires = shared_robot_desires;

    init_seed_desires();
}

namespace {
DeadlockForceState &epibtx_tick_deadlock_state() {
    static DeadlockForceState inst;
    return inst;
}
} // namespace

void EPIBTX_TICK::run_build_pass() {
    op_considered_run_ = 0;
    op_accepted_run_ = 0;
    op_multi_conflict_skip_run_ = 0;

    visited_counter++;
    for (const uint32_t r : order) {
        if (get_now() >= end_time) {
            break;
        }
        if (r < skipped_init_.size() && skipped_init_[r]) {
            continue;
        }
        if (visited[r] != visited_counter) {
            build(r);
        }
    }

    log_opsel_stats_if_enabled(op_considered_run_, op_accepted_run_, op_multi_conflict_skip_run_);
}

void EPIBTX_TICK::apply_deadlock_force_rotate() {
    // Idea 8 (TD): deadlock detection + force-rotate.
    // Override через отдельный канал — НЕ desires (inheritance мехmodify
    // EPIBTX_TICK_MICRO падал на ASSERT в remove_path когда desires мутировано
    // в обход reservation table).
    forced_first_action_override_.assign(robots.size(), -1);
    std::vector<ActionType> first_actions(robots.size(), ActionType::WAIT);
    for (uint32_t r = 0; r < robots.size(); r++) {
        // desires[r] может быть виртуальным (param-wait) → резолвим в base_op,
        // иначе get_operations()[virtual_id] = OOB → segfault.
        const WaitParam wp = resolve_op(desires[r]);
        if (wp.wait_dur > 0 && wp.wait_pos == 0) {
            first_actions[r] = ActionType::WAIT;
        } else {
            const auto &op = get_operations()[wp.base_op];
            if (!op.empty()) {
                first_actions[r] = op[0];
            }
        }
    }
    const auto decision = compute_deadlock_force_rotate(
            robots, first_actions, epibtx_tick_deadlock_state());
    if (decision.forced_agent != static_cast<uint32_t>(-1)) {
        forced_first_action_override_[decision.forced_agent] =
                static_cast<int8_t>(decision.chosen_action);
    }
}

void EPIBTX_TICK::solve() {
    run_build_pass();
    apply_deadlock_force_rotate();
}

double EPIBTX_TICK::get_score() const {
    return cur_score;
}

std::vector<uint32_t> EPIBTX_TICK::get_desires() const {
    return desires;
}

std::vector<ActionType> EPIBTX_TICK::get_actions() const {
    std::vector<ActionType> answer(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (r < forced_first_action_override_.size() &&
                forced_first_action_override_[r] >= 0) {
            answer[r] = static_cast<ActionType>(forced_first_action_override_[r]);
        } else {
            const WaitParam wp = resolve_op(desires[r]);
            if (wp.wait_dur > 0 && wp.wait_pos == 0) {
                // Вставленный WAIT стоит первым → первое действие = WAIT.
                answer[r] = ActionType::WAIT;
            } else {
                answer[r] = get_operations()[wp.base_op][0];
            }
        }
    }
    return answer;
}

std::vector<std::vector<ActionType>> EPIBTX_TICK::get_action_horizon() const {
    std::vector<std::vector<ActionType>> out;
    if (wait_cap_ == 0) {
        // Fixed-tick: canonical expansion (байт-в-байт прежний EPIBTX_TICK).
        out = expand_desires_to_action_horizon(desires);
    } else {
        // Param-wait: desires[r] может быть виртуальным op-id — раскрываем
        // вручную (expand_desires_to_action_horizon ASSERT'ит idx < ops.size()).
        out.assign(robots.size(), {});
        const auto &ops = get_operations();
        const uint32_t depth = get_config().planner.epibt.depth;
        for (uint32_t r = 0; r < robots.size(); r++) {
            const WaitParam wp = resolve_op(desires[r]);
            if (get_operation_depth(wp.base_op) == 0 && wp.wait_dur == 0) {
                out[r].push_back(ActionType::WAIT);
                continue;
            }
            const Operation &op = ops[wp.base_op];
            for (uint32_t t = 0; t < depth; t++) {
                if (wp.wait_dur > 0 && t == wp.wait_pos) {
                    for (uint32_t k = 0; k < wp.wait_dur; k++) {
                        out[r].push_back(ActionType::WAIT);
                    }
                }
                out[r].push_back(op[t]);
            }
        }
    }
    for (uint32_t r = 0; r < robots.size() && r < out.size(); r++) {
        if (r < forced_first_action_override_.size() &&
                forced_first_action_override_[r] >= 0 && !out[r].empty()) {
            out[r][0] = static_cast<ActionType>(forced_first_action_override_[r]);
        }
    }
    return out;
}

} // namespace straple
