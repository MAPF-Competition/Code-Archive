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
// Дамп БЕЗУСЛОВНЫЙ (планер всегда дампит план), но вся инфра под LORR_STATS →
// submission (LORR_STATS=OFF) не компилирует её → флагман байт-в-байт.
class PlanOpLog {
public:
    struct Frame {
        int tick = -1;
        // [agent] → операция планера строкой ("CCF"); пустая = агент без плана (стоит).
        std::vector<std::string> ops;
    };

    // Записать кадр: операцию (последовательность ActionType) каждого агента из horizon.
    // Безусловный дамп на каждый план от планера (дедуп по тику: повторный вызов за тот
    // же тик игнорируется). Планер ВСЕГДА дампит свой план — без флага и прореживания.
    void record(int tick, const std::vector<std::vector<ActionType>> &horizon);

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
