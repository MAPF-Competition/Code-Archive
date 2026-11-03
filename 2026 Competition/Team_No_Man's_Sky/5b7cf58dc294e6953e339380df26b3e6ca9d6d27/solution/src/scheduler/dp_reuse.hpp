#pragma once

#include <utils/time.hpp>

#include <chrono>
#include <cstdint>

namespace straple {

// persist-dp (config.scheduler.persist_dp / persist_dp_rebuild_budget_ms):
// строки dp[r] переживают вызовы шедулера (worker переиспользует инстанс, см.
// scheduler_dispatch.cpp), а rebuild_dp обновляет их ПОСТЕПЕННО oldest-first (по
// timestep_updated) в пределах короткого суб-бюджета. Строки, до которых не дошли за
// бюджет, остаются со СТАРЫМИ (stale) значениями — как DynamicHeuristicMatrix строит
// строки порциями от самых устаревших. Частичный rebuild ускоряет worker-итерацию →
// выше частота обновления расписания (свежее назначение). Занятые/исчезнувшие задачи
// в stale-строке отсеет lazy-skip в solve, впервые освободившиеся подберёт глобальный
// free_tasks-fallback. Дистанции в stale-строке слегка устаревшие — допустимо.
//
// Возвращает дедлайн для rebuild-цикла (НЕ для solve — solve получает остаток до
// end_time). budget_ms == 0 → кэпа нет (полный rebuild до end_time, поведение без
// reuse). Default-off.
[[nodiscard]] inline TimePoint dp_rebuild_deadline(TimePoint end_time, uint32_t budget_ms) {
    if (budget_ms == 0) {
        return end_time;
    }
    const TimePoint capped = get_now() + std::chrono::milliseconds(budget_ms);
    return capped < end_time ? capped : end_time;
}

} // namespace straple
