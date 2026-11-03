#include <environment/movement_heatmap.hpp>

#include <algorithm>


namespace straple {

void MovementHeatmap::ensure_sized(uint32_t map_size) {
    if (badness_.size() != map_size) {
        badness_.assign(map_size, 0.0f);
    }
}

bool MovementHeatmap::begin_commit(int tick, uint32_t map_size, double decay,
                                   uint32_t decay_mode) {
    if (tick == last_commit_tick_) {
        return false;
    }
    ensure_sized(map_size);
    if (decay_mode == 1u) {
        // LINEAR: вычитаем фиксированный шаг (1 − decay), пол 0.
        const float step = static_cast<float>(1.0 - decay);
        if (step > 0.0f) {
            for (float &value : badness_) {
                value -= step;
                if (value < 0.0f) {
                    value = 0.0f;
                }
            }
        }
    } else {
        // MULT (default).
        if (decay <= 0.0) {
            std::fill(badness_.begin(), badness_.end(), 0.0f);
        } else if (decay < 1.0) {
            const float decay_f = static_cast<float>(decay);
            for (float &value : badness_) {
                value *= decay_f;
            }
        }
    }
    last_commit_tick_ = tick;
    return true;
}

void MovementHeatmap::add(uint32_t cell, float weight) {
    if (cell < badness_.size()) {
        badness_[cell] += weight;
    }
}

void MovementHeatmap::accumulate(uint32_t cell, float weight, uint32_t add_mode,
                                 float cap) {
    if (cell >= badness_.size()) {
        return;
    }
    float &value = badness_[cell];
    if (add_mode == 1u) {
        if (weight > value) {
            value = weight;
        }
    } else {
        value += weight;
    }
    if (cap > 0.0f && value > cap) {
        value = cap;
    }
}

void MovementHeatmap::publish() {
    if (published_.size() != badness_.size()) {
        published_.assign(badness_.size(), 0.0f);
    }
    float maximum = 0.0f;
    for (size_t i = 0; i < badness_.size(); i++) {
        const float value = badness_[i];
        published_[i] = value;
        if (value > maximum) {
            maximum = value;
        }
    }
    published_max_ = maximum;
}

float MovementHeatmap::peak() const {
    float maximum = 0.0f;
    for (const float value : badness_) {
        if (value > maximum) {
            maximum = value;
        }
    }
    return maximum;
}

void MovementHeatmap::reset() {
    badness_.clear();
    published_.clear();
    published_max_ = 0.0f;
    last_commit_tick_ = -2;
}

MovementHeatmap &get_movement_heatmap() {
    static MovementHeatmap instance;
    return instance;
}

} // namespace straple
