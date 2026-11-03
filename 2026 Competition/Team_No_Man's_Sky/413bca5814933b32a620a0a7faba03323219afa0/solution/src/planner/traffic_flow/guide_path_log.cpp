#include <planner/traffic_flow/guide_path_log.hpp>

#ifdef LORR_STATS

#include <planner/traffic_flow/epibtx_tflow_service.hpp>

#include <algorithm>


namespace straple {

GuidePathLog &get_guide_path_log() {
    static GuidePathLog instance;
    return instance;
}

void GuidePathLog::record(int tick,
                          const std::shared_ptr<const TflowSnapshot> &snap,
                          uint32_t trunc) {
    if (!snap) {
        return;
    }
    std::lock_guard<std::mutex> lock(mtx_);
    // Дамп на КАЖДОМ обновлении снимка; дедуп по тику (повторный вызов за тот же тик —
    // STEP-worker/повторный next_command — игнорируем).
    if (tick >= 0 && tick == last_tick_) {
        return;
    }
    last_tick_ = tick;

    Frame frame;
    frame.tick = tick;
    frame.targets = snap->last_targets;  // цель tflow каждого агента (для верификации)
    frame.paths.reserve(snap->paths.size());
    for (const auto &path : snap->paths) {
        const uint32_t take =
                std::min<uint32_t>(trunc, static_cast<uint32_t>(path.size()));
        frame.paths.emplace_back(path.begin(), path.begin() + take);
    }
    // Весь traffic flow: sparse non-zero клетки поля присутствия (порог отсекает
    // затухший хвост). Поле тяжёлое и меняется медленно → свой (обычно больший)
    // страйд field_stride (0 → = guide_stride). presence пусто → поле не дампится.
    if (!snap->presence.empty()) {
        constexpr float kFieldEps = 0.05f;
        for (uint32_t cell = 1; cell < snap->presence.size(); cell++) {
            const float value = snap->presence[cell];
            if (value > kFieldEps) {
                frame.field.emplace_back(cell, value);
            }
        }
    }
    frames_.push_back(std::move(frame));
}

void GuidePathLog::reset() {
    std::lock_guard<std::mutex> lock(mtx_);
    frames_.clear();
    last_tick_ = -1;
}

} // namespace straple

#endif // LORR_STATS
