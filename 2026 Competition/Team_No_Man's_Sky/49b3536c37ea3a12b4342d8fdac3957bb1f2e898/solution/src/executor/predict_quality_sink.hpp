#pragma once

// Per-planning-round накопитель predict-quality метрик + atexit-flush в out.json.
//
// Цель: дать planner-команде такую же видимость промахов прогноза, как уже
// есть для timing-метрик (plannerTimes / schedulerTimes / executorTimes в
// out.json). Логика записи в JSON одна и та же — массив длины «количество
// planning round'ов».
//
// Откуда метрики (solution/src/executor/executor_dispatch.cpp; механика едина —
// «что планер получил на вход» vs «что реально, когда его план начинает
// исполняться», источник зависит от planner mode):
//   DEFAULT — log_predict_mismatch в DEFAULT-ветке Executor::process_new_plan:
//     env->curr_states (= predicted_states от прошлого process_new_plan, от
//     которого planner только что планировал) vs env->system_states;
//   TICK — per-tick resolve от фактического состояния: предикта нет,
//     round'ы не пишутся (пустые CSV-ячейки);
//   STEP — next_command_step_planner, каждый step boundary: launch-предикт
//     (step_async_last_predicted) vs actual на consume этого boundary;
//   SYNC_STEP — next_command_sync_step_planner: нулевой round на boundary
//     (солвер планирует от фактического состояния — промаха нет по механике).
//
// Куда пишем: sidecar NDJSON "<LORR_OUT_JSON>.predict.ndjson" (путь из env
// LORR_OUT_JSON, его выставляет scripts/benchmark.py; merge в out.json делает
// benchmark.py post-run). Env не задан — записи пропускаются.
//
// Буферизация: крупный stdio-буфер, БЕЗ per-round fflush (write() на hot-path
// под IO-штормом блокировал next_command → dead-tick цикл Simulator::move в
// последних тиках → SIGSEGV-класс, см. predict_quality_sink.cpp). Хвост буфера
// добирается явным flush_sink() из saveResults (локальная правка
// src/CompetitionSystem.cpp; на eval она пропадает вместе с самим sink'ом —
// bench-only механика).

#include <utility>


namespace straple {
namespace predict_quality {

// Регистрирует round в аккумуляторе. compared <= 0 — запись допустима (она
// показывает «нечего сравнить»), но в конечную avg-метрику не войдёт (см.
// benchmark.py: фильтр cmp>0).
void record_round(int system_timestep,
                  int agents_total,
                  int compared,
                  int pos_miss,
                  int ori_miss,
                  int node_miss,
                  long long manhattan_sum,
                  int manhattan_max,
                  int worst_agent);

// Финальный сброс stdio-буфера NDJSON-сinka. Вызывается из saveResults
// (CompetitionSystem.cpp) ДО `_exit(0)` в driver.cpp. No-op, если sink
// неактивен.
void flush_sink();

} // namespace predict_quality
} // namespace straple
