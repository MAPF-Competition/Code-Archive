#pragma once

// Per-tick / per-process_new_plan NDJSON tracing for executor analysis.
//
// Включается env LORR_EXECUTOR_TRACE=path. Default OFF — enabled() возвращает
// false и все log_* становятся cheap no-op (один атомарный bool check).
//
// Формат: NDJSON, по одной записи на строку. Файл открывается лениво на первом
// log_* вызове. Все события несут поле "type":
//   - "init"          — раз на initialize_policy.
//   - "plan"          — раз на process_new_plan.
//   - "robot"         — per-agent per-tick из next_command.
//   - "tick"          — per-tick aggregate из next_command (после robot-rows).
//
// Этот модуль НЕ зависит от nlohmann/json — JSON-строки собираются вручную для
// минимизации overhead'а в hot path. Записи буферизуются `std::ofstream` (по
// умолчанию).

#include <string>


namespace straple {
namespace exec_trace {

// Возвращает true, если LORR_EXECUTOR_TRACE задана непустая. Кэшируется на
// первом вызове.
bool enabled();

// =====================================================================
// Per-call helpers — call-site'ы передают уже посчитанные значения.
// Внутри строится NDJSON-строка и пишется в файл. Все вызовы no-op если
// !enabled().
// =====================================================================

void log_init(const char *executor_type,
              int agents_total,
              int rows,
              int cols,
              int max_counter,
              int action_time,
              int min_planner_communication_time,
              int window_size);

// Per-process_new_plan event. `agents_with_empty_staged` — количество агентов
// у которых после staging staged_actions[i].empty(). max_plan_length —
// максимум по plan[i].size(), поскольку MSEPIBTX даёт неоднородный horizon.
// `mcp_iters` для SMART = window_size, для DEFAULT можно ставить 0
// (SS-логика DEFAULT вне нашего видения).
void log_plan(int system_timestep,
              int agents_total,
              int max_plan_length,
              int window_size,
              int mcp_iters,
              int agents_with_empty_staged,
              int agents_with_empty_plan);

// Per-agent per-tick event. action_req — Action enum value (см. inc/common.h).
// command — "GO"/"STOP"; reason — короткий tag (см. ниже типичные значения).
//   STOP reasons: "staged_empty", "swap_blocked", "tpg_front_mismatch",
//                 "tpg_empty", "out_of_bounds", "rotation_invalid",
//                 "default_stop"
//   GO reasons:   "go_fw", "go_rotation", "go_wait", "default_go"
// Для STOP/FW случая полезно записать tpg_front_at_next и cell_occupant
// (отдельные поля): tpg_front_at_next = текущий front'ер очереди в next_loc
// (-1 если empty, -2 если unknown — например в DEFAULT обёртке).
// cell_occupant = id агента физически стоящего в next_loc (по env->system_states),
// -1 если никто.
void log_robot(int tick,
               int agent,
               int loc,
               int ori,
               int action_req,
               const char *command,
               const char *reason,
               int blocked_count,
               int staged_size,
               int next_loc,
               int tpg_front_at_next,
               int cell_occupant);

// Per-tick aggregate event. Считается тот же next_command что и robot-rows.
// fw_blocked = #STOP с staged_front == FW (то есть агенты которые хотели идти
// но не смогли). swap_detected = #агентов получивших swap_blocked'ом STOP.
void log_tick(int tick,
              int agents_total,
              int go_count,
              int stop_count,
              int fw_blocked,
              int swap_detected,
              int empty_staged_count);

// Per-process_new_plan event: насколько хорошо executor предсказал реальное
// состояние агентов. Сравнивает env->curr_states (предыдущий predicted_states,
// от которого planner только что планировал) c env->system_states (реальное
// физическое сейчас). Большой mismatch => planner работал от устаревшей картины.
//
//   agents_compared    — сколько агентов вошло в сравнение (curr_states может
//                        быть пустым на самом первом round'е).
//   pos_miss           — #агентов где predicted.location != system.location.
//   ori_miss           — #агентов где predicted.orientation != system.orientation.
//   node_miss          — #агентов где либо location, либо orientation не сошлись
//                        (= pos+ori-node mismatch, "node" в смысле "graph node
//                        с учётом направления", т.е. (cell, ori)-пара).
//   manhattan_sum      — Σ |Δrow| + |Δcol| (только location).
//   manhattan_max      — max Manhattan по всем агентам.
//   worst_agent        — id агента с max Manhattan (-1 если ничего не сравнили).
void log_predict_quality(int system_timestep,
                         int agents_total,
                         int agents_compared,
                         int pos_miss,
                         int ori_miss,
                         int node_miss,
                         long long manhattan_sum,
                         int manhattan_max,
                         int worst_agent);

} // namespace exec_trace
} // namespace straple
