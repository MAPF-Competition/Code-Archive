#include <environment/dynamic_graph_guidance.hpp>

#include <environment/map.hpp>

#include <algorithm>
#include <cstddef>
#include <limits>


namespace straple {

DynamicGraphGuidance &get_dynamic_gg() {
    static DynamicGraphGuidance instance;
    return instance;
}

bool DynamicGraphGuidance::begin_commit(int tick, uint32_t map_size, double decay) {
    if (tick == last_commit_tick_) {
        return false;
    }
    last_commit_tick_ = tick;
    if (flow_.size() != map_size) {
        flow_.assign(map_size, {0.0f, 0.0f, 0.0f, 0.0f});
        return true;
    }
    if (decay <= 0.0) {
        for (auto &cell_flow : flow_) {
            cell_flow.fill(0.0f);
        }
        return true;
    }
    if (decay >= 1.0) {
        return true;
    }
    const float decay_f = static_cast<float>(decay);
    for (auto &cell_flow : flow_) {
        for (float &value : cell_flow) {
            value *= decay_f;
        }
    }
    return true;
}

void DynamicGraphGuidance::add_flow(uint32_t from_cell, uint32_t dir, float weight) {
    if (from_cell >= flow_.size() || dir >= DIRECTIONS_NUM) {
        return;
    }
    flow_[from_cell][dir] += weight;
}

void DynamicGraphGuidance::publish() {
    published_ = flow_;
    float maximum = 0.0f;
    for (const auto &cell_flow : published_) {
        for (const float value : cell_flow) {
            if (value > maximum) {
                maximum = value;
            }
        }
    }
    published_max_ = maximum;
}

void DynamicGraphGuidance::rebuild_penalty(double usage_lambda,
                                           double contra_lambda,
                                           double anticipatory_lambda,
                                           double scale,
                                           uint32_t cap,
                                           const std::vector<uint32_t> *anticipated_inflow) {
    const Map &map = get_map();
    const uint32_t map_size = map.get_size();
    if (map_size <= 1u) {
        return;
    }
    if (penalty_.size() != map_size) {
        penalty_.assign(map_size, {0u, 0u, 0u, 0u});
    } else {
        for (auto &cell_penalty : penalty_) {
            cell_penalty.fill(0u);
        }
    }

    const bool reactive_on =
            (usage_lambda > 0.0 || contra_lambda > 0.0)
            && published_.size() == map_size && published_max_ > 1e-6f;
    const bool anticipatory_on =
            anticipatory_lambda > 0.0 && anticipated_inflow != nullptr
            && anticipated_inflow->size() == static_cast<std::size_t>(map_size) * DIRECTIONS_NUM;

    uint32_t inflow_max = 0u;
    if (anticipatory_on) {
        for (const uint32_t value : *anticipated_inflow) {
            if (value > inflow_max) {
                inflow_max = value;
            }
        }
    }
    const bool anticipatory_live = anticipatory_on && inflow_max > 0u;
    if (!reactive_on && !anticipatory_live) {
        max_penalty_ = 0u;
        ready_.store(false, std::memory_order_release);
        return;
    }

    const double inv_flow_max = reactive_on ? (1.0 / static_cast<double>(published_max_)) : 0.0;
    const double inv_inflow_max =
            anticipatory_live ? (1.0 / static_cast<double>(inflow_max)) : 0.0;

    const int32_t rows = static_cast<int32_t>(map.get_rows());
    const int32_t cols = static_cast<int32_t>(map.get_cols());
    // dir convention: 0=EAST(+col), 1=SOUTH(+row), 2=WEST(-col), 3=NORTH(-row).
    constexpr int32_t kNeighborRow[DIRECTIONS_NUM] = {0, 1, 0, -1};
    constexpr int32_t kNeighborCol[DIRECTIONS_NUM] = {1, 0, -1, 0};

    uint32_t maximum = 0u;
    for (uint32_t cell = 1u; cell < map_size; cell++) {
        if (!map.is_free(cell)) {
            continue;
        }
        const int32_t row = static_cast<int32_t>((cell - 1u) / static_cast<uint32_t>(cols));
        const int32_t col = static_cast<int32_t>((cell - 1u) % static_cast<uint32_t>(cols));
        for (uint32_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
            const int32_t neighbor_row = row + kNeighborRow[dir];
            const int32_t neighbor_col = col + kNeighborCol[dir];
            if (neighbor_row < 0 || neighbor_row >= rows
                || neighbor_col < 0 || neighbor_col >= cols) {
                continue;
            }
            const uint32_t neighbor_cell =
                    static_cast<uint32_t>(neighbor_row) * static_cast<uint32_t>(cols)
                    + static_cast<uint32_t>(neighbor_col) + 1u;
            if (!map.is_free(neighbor_cell)) {
                continue;
            }
            const uint32_t opposite_dir = (dir + 2u) % DIRECTIONS_NUM;
            double weighted = 0.0;
            if (reactive_on) {
                if (usage_lambda > 0.0) {
                    weighted += usage_lambda
                                * static_cast<double>(published_[cell][dir]) * inv_flow_max;
                }
                if (contra_lambda > 0.0) {
                    weighted += contra_lambda
                                * static_cast<double>(published_[neighbor_cell][opposite_dir])
                                * inv_flow_max;
                }
            }
            if (anticipatory_live) {
                // Предсказанный встречный поток ребра (cell → neighbor): агенты,
                // входящие в cell в направлении opp(dir), едут по ребру навстречу.
                const uint32_t oncoming = (*anticipated_inflow)[
                        static_cast<std::size_t>(cell) * DIRECTIONS_NUM + opposite_dir];
                weighted += anticipatory_lambda
                            * static_cast<double>(oncoming) * inv_inflow_max;
            }
            if (weighted <= 0.0) {
                continue;
            }
            // Кламп в double ДО каста: экстремальные env-λ/scale не должны
            // уводить double→uint32 конверсию за диапазон (UB).
            const double effective_cap = (cap > 0u)
                    ? static_cast<double>(cap)
                    : static_cast<double>(std::numeric_limits<uint32_t>::max() - 1u);
            const uint32_t penalty_value = static_cast<uint32_t>(
                    std::min(weighted * scale + 0.5, effective_cap));
            if (penalty_value == 0u) {
                continue;
            }
            penalty_[cell][dir] = penalty_value;
            if (penalty_value > maximum) {
                maximum = penalty_value;
            }
        }
    }
    max_penalty_ = maximum;
    ready_.store(maximum > 0u, std::memory_order_release);
}

void DynamicGraphGuidance::reset() {
    flow_.clear();
    published_.clear();
    published_max_ = 0.0f;
    penalty_.clear();
    max_penalty_ = 0u;
    ready_.store(false, std::memory_order_release);
    last_commit_tick_ = -2;
}

} // namespace straple
