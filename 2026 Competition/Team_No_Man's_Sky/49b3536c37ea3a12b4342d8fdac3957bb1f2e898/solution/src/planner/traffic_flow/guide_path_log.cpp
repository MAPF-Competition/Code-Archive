#include <planner/traffic_flow/guide_path_log.hpp>

#include <planner/traffic_flow/epibtx_tflow_service.hpp>

#include <algorithm>


namespace straple {

GuidePathLog &get_guide_path_log() {
    static GuidePathLog instance;
    return instance;
}

void GuidePathLog::record(int tick,
                          const std::shared_ptr<const TflowSnapshot> &snap,
                          uint32_t trunc, uint32_t guide_stride,
                          uint32_t field_stride) {
    if (!snap) {
        return;
    }
    std::lock_guard<std::mutex> lock(mtx_);
    // Страйд+дедуп по ЗАЗОРУ тиков (а НЕ tick%N): кадр руслов пишем, если с прошлого
    // прошло ≥guide_stride тиков. Гейт tick%N ломался, когда delay-событие сдвигало
    // boundary-тики с кратных N (дамп замирал). Заодно это дедуп повторного вызова
    // за тот же тик (STEP-worker/повторный next_command).
    const int gstride = guide_stride == 0u ? 1 : static_cast<int>(guide_stride);
    if (tick >= 0 && last_tick_ >= 0 && tick < last_tick_ + gstride) {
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
    const int fstride = field_stride == 0u ? gstride : static_cast<int>(field_stride);
    const bool do_field = (last_field_tick_ < 0) || (tick >= last_field_tick_ + fstride);
    if (do_field && !snap->presence.empty()) {
        last_field_tick_ = tick;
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
    last_field_tick_ = -1;
}

} // namespace straple
