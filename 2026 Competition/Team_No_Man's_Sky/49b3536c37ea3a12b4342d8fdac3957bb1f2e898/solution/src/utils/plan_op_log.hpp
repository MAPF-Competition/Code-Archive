#pragma once

// Виз-инфраструктура (out.json["plannerOps"] для scripts/viewer.html) целиком
// под LORR_STATS: на submission (compile.sh, -DLORR_STATS=OFF) НЕ компилируется —
// как остальная stats-виз. Локально/benchmark.py LORR_STATS=ON (дефолт).
#ifdef LORR_STATS

#include <environment/action_model.hpp>

#include <cstdint>
#include <mutex>
#include <string>
#include <vector>


namespace straple {

// Глобальный лог ПЛАНА планера для ЛОКАЛЬНОЙ визуализации (out.json["plannerOps"],
// рендерится scripts/viewer.html по клику на агента). На каждом планинг-boundary'е
// сохраняется операция каждого агента — последовательность действий F/R/C/w, которую
// планер выдал (get_action_horizon() в диспатче), независимо от типа планера.
// Читается один раз в конце прогона (frames) при дампе из CompetitionSystem.
// Default-неактивен: пока record не зовётся (plan_dump=false) — пуст, нулевой оверхед,
// флагман байт-в-байт.
class PlanOpLog {
public:
    struct Frame {
        int tick = -1;
        // [agent] → операция планера строкой ("CCF"); пустая = агент без плана (стоит).
        std::vector<std::string> ops;
    };

    // Записать кадр: операцию (последовательность ActionType) каждого агента из horizon.
    // Прореживание по ЗАЗОРУ тиков (устойчиво к delay-сдвигам boundary'ев): кадр пишется,
    // если прошло ≥stride тиков с прошлого (stride==0 → каждый вызов).
    void record(int tick, const std::vector<std::vector<ActionType>> &horizon, uint32_t stride);

    [[nodiscard]] const std::vector<Frame> &frames() const {
        return frames_;
    }
    [[nodiscard]] bool empty() const {
        return frames_.empty();
    }

    void reset();

private:
    std::vector<Frame> frames_;
    int last_tick_ = -1;
    std::mutex mtx_;
};

[[nodiscard]] PlanOpLog &get_plan_op_log();

} // namespace straple

#endif // LORR_STATS
