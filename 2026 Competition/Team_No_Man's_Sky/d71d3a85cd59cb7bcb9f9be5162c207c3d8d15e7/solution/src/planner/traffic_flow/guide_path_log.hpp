#pragma once

// Виз-инфраструктура (out.json["guidePaths"]/["trafficFlow"] для scripts/viewer.html)
// целиком под LORR_STATS: на submission (compile.sh, -DLORR_STATS=OFF) НЕ компилируется —
// как plannerOps (plan_op_log). Локально/benchmark.py LORR_STATS=ON (дефолт) → активна.
#ifdef LORR_STATS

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
    // Дамп на КАЖДОМ обновлении снимка (дедуп по тику: повторный вызов за тот же тик
    // игнорируется). Поле присутствия дампится тем же кадром, если snap->presence
    // непусто. snap==nullptr → no-op.
    void record(int tick, const std::shared_ptr<const TflowSnapshot> &snap,
                uint32_t trunc);

    [[nodiscard]] const std::vector<Frame> &frames() const {
        return frames_;
    }
    [[nodiscard]] bool empty() const {
        return frames_.empty();
    }

    void reset();

private:
    std::vector<Frame> frames_;
    int last_tick_ = -1;        // тик последнего записанного кадра (дедуп)
    std::mutex mtx_;
};

[[nodiscard]] GuidePathLog &get_guide_path_log();

} // namespace straple

#endif // LORR_STATS
