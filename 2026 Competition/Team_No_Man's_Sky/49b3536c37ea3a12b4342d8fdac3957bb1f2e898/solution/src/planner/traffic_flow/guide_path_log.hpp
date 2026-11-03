#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>


namespace straple {

struct TflowSnapshot;

// Глобальный лог guide-путей для ЛОКАЛЬНОЙ визуализации (out.json["guidePaths"],
// рендерится scripts/viewer.html при клике на агента). Наполняется на STEP-worker
// потоке раз в тик (record с дедупом по tick), читается один раз в конце прогона
// (frames) при дампе из driver.cpp. Default-неактивен: пока record не зовётся
// (tflow_dump=false) — пуст, нулевой оверхед и флагман байт-в-байт.
class GuidePathLog {
public:
    struct Frame {
        int tick = -1;
        // [agent] → первые ≤trunc клеток guide-пути (1-based cell pos, как paths_).
        std::vector<std::vector<uint32_t>> paths;
        // Весь traffic flow на этом тике: sparse non-zero клетки поля присутствия
        // (cell 1-based, value). Пусто, если tflow_dump_field выключен.
        std::vector<std::pair<uint32_t, float>> field;
        // [agent] → цель tflow (1-based cell), к которой строилось русло (last_targets
        // снимка). Для верификации «идёт ли русло к своей цели». 0 = нет цели.
        std::vector<uint32_t> targets;
    };

    // Записать кадр: первые ≤trunc клеток guide-пути каждого агента из снимка.
    // Прореживание по ЗАЗОРУ тиков (устойчиво к delay-сдвигам boundary'ев, в отличие
    // от tick%N): кадр руслов пишется, если прошло ≥guide_stride тиков с прошлого;
    // поле присутствия — если прошло ≥field_stride (0 → =guide_stride) И snap->presence
    // непусто. snap==nullptr → no-op.
    void record(int tick, const std::shared_ptr<const TflowSnapshot> &snap,
                uint32_t trunc, uint32_t guide_stride, uint32_t field_stride);

    [[nodiscard]] const std::vector<Frame> &frames() const {
        return frames_;
    }
    [[nodiscard]] bool empty() const {
        return frames_.empty();
    }

    void reset();

private:
    std::vector<Frame> frames_;
    int last_tick_ = -1;        // тик последнего записанного кадра руслов
    int last_field_tick_ = -1;  // тик последнего кадра с полем присутствия
    std::mutex mtx_;
};

[[nodiscard]] GuidePathLog &get_guide_path_log();

} // namespace straple
