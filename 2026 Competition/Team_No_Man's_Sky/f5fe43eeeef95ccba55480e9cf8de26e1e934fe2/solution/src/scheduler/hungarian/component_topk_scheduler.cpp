#include <scheduler/hungarian/component_topk_scheduler.hpp>

#include <bridge/world.hpp>
#include <environment/component_field.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/position.hpp>
#include <environment/task.hpp>
#include <utils/config.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace straple {

namespace {

constexpr uint64_t kDistMax = std::numeric_limits<uint32_t>::max();

// Walls-aware дистанция клетка→клетка: min по 4 ориентациям источника
// (зеркало приватного TopkHungarianGreedyScheduler::hm_from_cell) — метрика,
// которой планер реально меряет пути; кормит weighted-пути графа компонент.
uint32_t min_direction_distance(const uint32_t cell_1based, const uint32_t target_pos) {
    uint32_t best = std::numeric_limits<uint32_t>::max();
    for (uint32_t dir = 0; dir < 4; dir++) {
        const uint32_t node = get_graph().get_node(Position(cell_1based, dir));
        if (node == 0) {
            continue;
        }
        const uint32_t d = get_hm().get(node, target_pos);
        if (d < best) {
            best = d;
        }
    }
    return best;
}

} // namespace

void ComponentTopkScheduler::update(const uint32_t timestep) {
    committed_task_.assign(robots.size(), kNoTask);
    for (uint32_t r = 0; r < robots.size(); r++) {
        committed_task_[r] = static_cast<uint32_t>(robots[r].task_id);
    }
    TopkHungarianGreedyScheduler::update(timestep);
    refresh_component_state();
}

uint32_t ComponentTopkScheduler::get_dist(const uint32_t r, const uint32_t t) const {
    const uint32_t base = TopkHungarianGreedyScheduler::get_dist(r, t);
    if (!component_active_ || t == kNoTask || t >= task_target.size()) {
        return base;
    }
    // Lookahead-роботы (default off) меряются от точки завершения текущей
    // задачи; штраф компонент считаем от фактической позиции — приближение.
    const ComponentField &field = get_component_field();
    uint64_t dist = base;
    const int32_t from = field.component_of(robots[r].pos.get_pos());
    const int32_t to = field.component_of(task_target[t]);
    if (from >= 0 && to >= 0 && from != to) {
        dist += comp_pair_penalty_[static_cast<size_t>(from) * field.component_count() + to];
    }
    if (t < task_route_penalty_.size()) {
        dist += task_route_penalty_[t];
    }
    return static_cast<uint32_t>(std::min(dist, kDistMax));
}

// Один раз за solve (после базового update, до rebuild_dp): нагрузка
// направленных рёбер от закоммиченных маршрутов → K×K таблица штрафов пар
// компонент → штрафы внутренних маршрутов free-задач. Дальше get_dist работает
// O(1)-lookup'ами, таблицы read-only на время параллельного rebuild_dp.
void ComponentTopkScheduler::refresh_component_state() {
    component_lambda = get_config().scheduler.component_lambda;
    headon_lambda = get_config().scheduler.component_headon_lambda;
    time_hops = get_config().scheduler.component_time_hops;
    const ComponentField &field = get_component_field();
    component_active_ = component_lambda > 0.0 && !field.empty();
    if (!component_active_) {
        return;
    }

    if (get_config().scheduler.component_weighted_paths) {
        get_component_field().ensure_weighted_paths(&min_direction_distance);
    }

    load_buckets_ = (time_hops > 0) ? kMaxTimeBuckets : 1;
    comp_edge_load_.assign(static_cast<size_t>(field.edge_count()) * 2 * load_buckets_, 0);
    for (uint32_t r = 0; r < robots.size(); r++) {
        const uint32_t t = committed_task_[r];
        if (t == kNoTask || !task_pool.contains(t)) {
            continue;
        }
        const Task &task = task_pool.at(t);
        int32_t current = field.component_of(robots[r].pos.get_pos());
        // hop_index сквозной через ВЕСЬ маршрут (позиция → pickup → ... →
        // delivery): временная шкала агента непрерывна.
        uint32_t hop_index = 0;
        for (const uint32_t waypoint : task.targets) {
            const int32_t next = field.component_of(waypoint);
            if (next < 0) {
                continue;
            }
            if (current >= 0 && current != next) {
                add_route_load(static_cast<uint32_t>(current), static_cast<uint32_t>(next), hop_index);
            }
            current = next;
        }
    }

    const uint32_t count = field.component_count();
    comp_pair_penalty_.assign(static_cast<size_t>(count) * count, 0);
    for (uint32_t from = 0; from < count; from++) {
        for (uint32_t to = 0; to < count; to++) {
            if (from != to) {
                comp_pair_penalty_[static_cast<size_t>(from) * count + to] = pair_penalty(from, to);
            }
        }
    }

    // Внутренние сегменты задачи считаются от hop=0 у pickup — приближение
    // (честный offset = хопы robot→pickup, но он свой у каждой пары (r,t), а
    // таблица per-task; при time_hops=0 разницы нет).
    task_route_penalty_.assign(task_target.size(), 0);
    for (const uint32_t t : free_tasks) {
        const Task &task = task_pool.at(t);
        uint64_t penalty = 0;
        int32_t previous = -1;
        for (const uint32_t waypoint : task.targets) {
            const int32_t component = field.component_of(waypoint);
            if (component < 0) {
                continue;
            }
            if (previous >= 0 && previous != component) {
                penalty += comp_pair_penalty_[static_cast<size_t>(previous) * count + component];
            }
            previous = component;
        }
        if (t < task_route_penalty_.size()) {
            task_route_penalty_[t] = static_cast<uint32_t>(std::min(penalty, kDistMax));
        }
    }
}

uint32_t ComponentTopkScheduler::bucket_of(const uint32_t hop_index) const {
    if (time_hops == 0) {
        return 0;
    }
    return std::min(hop_index / time_hops, load_buckets_ - 1);
}

size_t ComponentTopkScheduler::load_slot(
        const int32_t edge, const uint32_t from, const uint32_t to, const uint32_t hop_index) const {
    const uint32_t direction_bit = (from < to) ? 0u : 1u;
    return (static_cast<size_t>(edge) * 2 + direction_bit) * load_buckets_ + bucket_of(hop_index);
}

void ComponentTopkScheduler::add_route_load(
        const uint32_t from, const uint32_t to, uint32_t &hop_index) {
    const ComponentField &field = get_component_field();
    uint32_t current = from;
    // guard: weighted next-hop с per-source аппроксимацией (representative-
    // клетки) теоретически может дать несогласованный маршрут — не крутимся.
    uint32_t guard = field.component_count() + 1;
    while (current != to && guard-- > 0) {
        const int32_t next = field.next_hop(current, to);
        if (next < 0) {
            break;
        }
        const int32_t edge = field.edge_between(current, static_cast<uint32_t>(next));
        if (edge >= 0) {
            comp_edge_load_[load_slot(edge, current, static_cast<uint32_t>(next), hop_index)]++;
        }
        current = static_cast<uint32_t>(next);
        hop_index++;
    }
}

uint32_t ComponentTopkScheduler::pair_penalty(const uint32_t from, const uint32_t to) const {
    const ComponentField &field = get_component_field();
    // Встречный поток штрафуется headon_lambda (0 → как попутный, т.е.
    // ненаправленная сумма = прежнее поведение байт-в-байт).
    const double opposite_lambda = (headon_lambda > 0.0) ? headon_lambda : component_lambda;
    double accumulated = 0.0;
    uint32_t current = from;
    uint32_t hop_index = 0;
    uint32_t guard = field.component_count() + 1;
    while (current != to && guard-- > 0) {
        const int32_t next = field.next_hop(current, to);
        if (next < 0) {
            break;
        }
        const int32_t edge = field.edge_between(current, static_cast<uint32_t>(next));
        if (edge >= 0) {
            const uint32_t capacity = std::max<uint32_t>(1, field.capacity_of(edge));
            const uint32_t same_load =
                    comp_edge_load_[load_slot(edge, current, static_cast<uint32_t>(next), hop_index)];
            const uint32_t opposite_load =
                    comp_edge_load_[load_slot(edge, static_cast<uint32_t>(next), current, hop_index)];
            accumulated += (component_lambda * same_load + opposite_lambda * opposite_load) / capacity;
        }
        current = static_cast<uint32_t>(next);
        hop_index++;
    }
    if (accumulated <= 0.0) {
        return 0;
    }
    return static_cast<uint32_t>(std::min<double>(std::llround(accumulated), static_cast<double>(kDistMax)));
}

} // namespace straple
