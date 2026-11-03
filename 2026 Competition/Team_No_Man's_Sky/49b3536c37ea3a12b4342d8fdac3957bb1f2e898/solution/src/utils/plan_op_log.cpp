#include <utils/plan_op_log.hpp>

#ifdef LORR_STATS

namespace straple {

PlanOpLog &get_plan_op_log() {
    static PlanOpLog instance;
    return instance;
}

void PlanOpLog::record(int tick, const std::vector<std::vector<ActionType>> &horizon, uint32_t stride) {
    std::lock_guard<std::mutex> lock(mtx_);
    if (last_tick_ >= 0 && stride > 0u && tick < last_tick_ + static_cast<int>(stride)) {
        return;
    }
    last_tick_ = tick;
    Frame frame;
    frame.tick = tick;
    frame.ops.reserve(horizon.size());
    for (const auto &op : horizon) {
        std::string encoded;
        encoded.reserve(op.size());
        for (const ActionType action : op) {
            encoded.push_back(action_to_char(action));
        }
        frame.ops.push_back(std::move(encoded));
    }
    frames_.push_back(std::move(frame));
}

void PlanOpLog::reset() {
    std::lock_guard<std::mutex> lock(mtx_);
    frames_.clear();
    last_tick_ = -1;
}

} // namespace straple

#endif // LORR_STATS
