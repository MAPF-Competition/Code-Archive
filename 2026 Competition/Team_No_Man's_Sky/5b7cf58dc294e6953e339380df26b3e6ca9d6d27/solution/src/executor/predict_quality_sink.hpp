#pragma once

// Per-planning-round накопитель predict-quality метрик + atexit-flush в out.json.
//
// Цель: дать planner-команде такую же видимость промахов прогноза, как уже
// есть для timing-метрик (plannerTimes / schedulerTimes / executorTimes в
// out.json). Логика записи в JSON одна и та же — массив длины «количество
// planning round'ов».
//
// Откуда метрики: solution/src/executor/executor_dispatch.cpp,
// log_predict_mismatch — на входе Executor::process_new_plan он сравнивает
// env->curr_states (= predicted_states от прошлого process_new_plan, от
// которого planner только что планировал) c env->system_states (реальное
// физическое сейчас) и вызывает record_round.
//
// Куда пишем: путь к out.json берём из env LORR_OUT_JSON (его выставляет
// scripts/benchmark.py зеркалом CLI -o). Если переменная не задана — flush
// просто пропускается (стдерр-вывод [predict] и NDJSON-trace при этом
// продолжают работать независимо).
//
// Запись в out.json происходит однажды через std::atexit, регистрируемый при
// первом record_round. saveResults в src/CompetitionSystem.cpp пишется в
// main() ДО atexit, поэтому мы открываем уже сформированный файл, дописываем
// 5 массивов и сохраняем обратно. NB: src/CompetitionSystem.cpp /
// src/Evaluation.cpp — unmodifiable, поэтому встроиться в их саму сериализацию
// нельзя; post-modify через atexit — единственный legal способ из нашей
// территории.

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

} // namespace predict_quality
} // namespace straple
