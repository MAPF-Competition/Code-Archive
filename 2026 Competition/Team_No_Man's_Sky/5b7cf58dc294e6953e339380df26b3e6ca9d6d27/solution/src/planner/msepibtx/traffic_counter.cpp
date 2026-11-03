#include <planner/msepibtx/traffic_counter.hpp>

#include <cmath>


namespace straple {

TrafficCounter &TrafficCounter::instance() {
    static TrafficCounter inst;
    return inst;
}

void TrafficCounter::ensure_init(uint32_t num_pos) {
    if (initialized_ && num_pos_ == num_pos) {
        return;
    }
    num_pos_ = num_pos;
    cells_.assign(static_cast<size_t>(num_pos) * 4, Cell{});
    rebuild_decay_table();
    initialized_ = true;
}

void TrafficCounter::set_decay(double decay) {
    if (decay == decay_) {
        return;
    }
    decay_ = decay;
    rebuild_decay_table();
}

void TrafficCounter::set_now(uint32_t now) {
    now_ = now;
}

void TrafficCounter::reset_state() {
    if (!initialized_) {
        return;
    }
    cells_.assign(cells_.size(), Cell{});
    now_ = 0;
}

void TrafficCounter::rebuild_decay_table() {
    decay_table_[0] = 1.0;
    for (uint32_t k = 1; k < kDecayTableSize; k++) {
        decay_table_[k] = decay_table_[k - 1] * decay_;
    }
}

double TrafficCounter::decay_pow(uint32_t k) const {
    if (k < kDecayTableSize) {
        return decay_table_[k];
    }
    return std::pow(decay_, static_cast<double>(k));
}

void TrafficCounter::on_move(uint32_t pos, uint32_t dir) {
    if (!initialized_) {
        return;
    }
    const size_t idx = static_cast<size_t>(pos) * 4 + dir;
    if (idx >= cells_.size()) {
        return;
    }
    Cell &c = cells_[idx];
    if (c.value > 0.0 && now_ > c.last_tick) {
        const uint32_t delta = now_ - c.last_tick;
        c.value *= decay_pow(delta);
    }
    c.value += 1.0;
    c.last_tick = now_;
}

double TrafficCounter::read(uint32_t pos, uint32_t dir) const {
    if (!initialized_) {
        return 0.0;
    }
    const size_t idx = static_cast<size_t>(pos) * 4 + dir;
    if (idx >= cells_.size()) {
        return 0.0;
    }
    const Cell &c = cells_[idx];
    if (c.value == 0.0 || now_ < c.last_tick) {
        return c.value;
    }
    const uint32_t delta = now_ - c.last_tick;
    if (delta == 0) {
        return c.value;
    }
    return c.value * decay_pow(delta);
}

} // namespace straple
