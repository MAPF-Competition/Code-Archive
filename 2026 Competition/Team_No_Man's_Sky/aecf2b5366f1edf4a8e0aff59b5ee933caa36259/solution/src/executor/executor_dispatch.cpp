// Единая реализация методов class Executor (inc/Executor.h) с рантайм-диспатчем
// между тремя policy по straple::get_config().executor.type. Раньше на каждую
// policy был свой .cpp, переопределяющий Executor::{initialize, process_new_plan,
// next_command, mcp}, и они не линковались вместе. После переноса выбора в
// рантайм через env (LORR_EXECUTOR, дефолт straple::get_config().executor.type
// из solution/src/utils/config.hpp) мы собираем один бинарник — в нём
// ровно один набор Executor-методов, а он делегирует исполнение нужной
// реализации.

#include "Executor.h"

#include <cstring>
#include <map>
#include <set>
#include <thread>

#include "SharedEnv.h"
#include "default_executor.h"
#include <bridge/shared_env_bridge.hpp>
#include <bridge/shared_env_bridge_internal.hpp>
#include <bridge/world.hpp>
#include <executor/executor.hpp>
#include <executor/executor_rolling_policy.hpp>
#include <executor/executor_smart_policy.hpp>
#include <executor/executor_lookahead_policy.hpp>
#include <executor/executor_micro_policy.hpp>
#include <executor/executor_priority_tpg_policy.hpp>
#include <executor/async_step_planner.hpp>
#include <executor/epibtx_series.hpp>
#include <executor/executor_series.hpp>
#include <environment/environment_series.hpp>
#include <utils/resource_series.hpp>
#include <planner/epibtx/epibtx.hpp>
#include <executor/executor_trace.hpp>
#include <executor/predict_quality_sink.hpp>
#include <environment/dynamic_graph_guidance.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/movement_heatmap.hpp>
#include <environment/position.hpp>
#include <bridge/world.hpp>
#include <utils/config.hpp>
#include <utils/head_conflict_guard.hpp>
#include <utils/parallel_for.hpp>
#ifdef LORR_STATS
#include <utils/plan_op_log.hpp>
#endif
#include <utils/head_on_f_deadlock.hpp>
#include <planner/epibt/epibt.hpp>
#include <planner/epibt/epibt_lns.hpp>
#include <planner/epibt/pepibt_lns.hpp>
#include <planner/epibtx/epibtx.hpp>
#include <planner/epibtx_lns/epibtx_lns.hpp>
#include <planner/pepibtx/pepibtx_lns2.hpp>
#include <planner/epibtx_micro/epibtx_micro.hpp>
#include <planner/planner_dispatch.hpp>
#include <planner/tick_dijkstra/tick_dijkstra.hpp>
#include <planner/epibtx_micro/epibtx_micro_lns.hpp>
#include <planner/epibtx_snapshot/epibtx_snapshot.hpp>
#include <planner/pepibtx/pepibtx_micro_lns.hpp>
#include <planner/msepibtx/msepibtx.hpp>
#include <planner/msepibtx/msepibtx_lns.hpp>
#include <planner/msepibtx/msepibtx_lns2.hpp>
#include <planner/msepibtx/msepibtx_lns3.hpp>
#include <planner/msepibtx/pmsepibtx_lns.hpp>
#include <planner/msepibtx/pmsepibtx_lns2.hpp>
#include <planner/msepibtx/pmsepibtx_lns3.hpp>
#include <planner/pibt/pibt.hpp>
#include <utils/assert.hpp>
#include <utils/log.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <unistd.h>
#include <unordered_map>
#include <utility>
#include <vector>


namespace {

[[nodiscard]] straple::rolling_executor::PolicyConfig rolling_defaults() {
    straple::rolling_executor::PolicyConfig c;
    c.use_blocked_priority = true;
    c.stop_if_delayed = false;
    c.use_chain_push = true;
    c.chain_push_min_blocked = 0;
    c.use_queue_bypass = false;
    c.chain_push_unlimited = false;
    c.chain_push_max_depth = 1;
    return c;
}

[[nodiscard]] straple::rolling_executor::PolicyConfig chain_push_defaults() {
    straple::rolling_executor::PolicyConfig c;
    c.use_blocked_priority = true;
    c.stop_if_delayed = false;
    c.use_chain_push = true;
    c.chain_push_min_blocked = 0;
    c.use_queue_bypass = false;
    // unlimited=true вызывал dead-tick на room-стиле карт
    // (см. solution/motion_metrics_executor_tuning.md).
    c.chain_push_unlimited = false;
    c.chain_push_max_depth = 32;
    // Edge reservations: попробовали — не помогло (-48% total → катастрофа
    // имеет другую причину, не swap-conflicts). Откатываем к OFF.
    c.use_edge_reservations = false;
    return c;
}

// =====================================================================
// Predict-quality probe.
//
// Вызывается ТОЛЬКО из DEFAULT-mode ветки Executor::process_new_plan (перед
// делегацией executor-backend'у) — единственный путь, где возвращаемый
// predicted = настоящий forward-предикт plan-round'а. В STEP/SYNC_STEP/TICK
// путь не существует: их предикт-метрика пишется на step boundary
// (next_command_step_planner / next_command_sync_step_planner), а TICK решает
// per-tick от фактического состояния — предикта нет, round'ы не пишутся.
// Сравнивает env->curr_states (это predicted_states, которые executor
// возвратил из ПРЕДЫДУЩЕГО process_new_plan и от которых planner только что
// отпланировал) c env->system_states (реальное физическое состояние сейчас).
// Механика метрики едина для всех режимов: «что планер получил на вход» vs
// «что реально на момент, когда его план начинает исполняться».
// Большой mismatch ⇒ planner работал от устаревшей картины: к моменту, когда
// его новый план превратится в staged_actions, агенты уже не там, где он
// думал, что они будут.
//
// Включается двумя независимыми каналами:
//   1. LORR_EXECUTOR_TRACE=path → NDJSON event {"type":"predict",...} в
//      общем trace-файле (см. executor_trace.hpp).
//   2. LORR_PREDICT_QUALITY=1   → одна строка в stderr на каждый planning
//      round (human-readable). Полезно когда NDJSON не нужен.
//
// Если оба выключены — probe становится cheap no-op (один atomic-bool +
// один env-cache-check, в hot-path не тащит ничего).
// =====================================================================
void log_predict_mismatch(SharedEnvironment *env) {
    static const bool stderr_enabled = []() {
        const char *p = std::getenv("LORR_PREDICT_QUALITY");
        if (p == nullptr || p[0] == '\0') {
            return false;
        }
        return p[0] != '0' || p[1] != '\0';
    }();
    // out.json sink активен, если задан путь LORR_OUT_JSON (benchmark.py его
    // зеркалит из CLI -o). Тогда probe нужен независимо от stderr/NDJSON.
    static const bool out_json_sink_enabled = []() {
        const char *p = std::getenv("LORR_OUT_JSON");
        return p != nullptr && p[0] != '\0';
    }();
    if (!stderr_enabled && !out_json_sink_enabled && !straple::exec_trace::enabled()) {
        return;
    }
    if (env == nullptr) {
        return;
    }
    const int agents_total = env->num_of_agents;
    if (agents_total <= 0) {
        return;
    }

    const auto &predicted = env->curr_states;
    const auto &actual = env->system_states;
    const size_t bound = std::min(predicted.size(), actual.size());
    const int compared = static_cast<int>(std::min(static_cast<size_t>(agents_total), bound));

    const int cols = env->cols > 0 ? env->cols : 1;

    // pos_miss  — только location  (агент НЕ в той клетке, где его ждали).
    // ori_miss  — только orientation (агент в нужной клетке, но смотрит не туда).
    // node_miss — pos OR ori (агент НЕ в той (cell, ori)-вершине графа).
    int pos_miss = 0;
    int ori_miss = 0;
    int node_miss = 0;
    long long manhattan_sum = 0;
    int manhattan_max = 0;
    int worst_agent = -1;
    for (int i = 0; i < compared; i++) {
        const ::State &p = predicted[static_cast<size_t>(i)];
        const ::State &a = actual[static_cast<size_t>(i)];
        const bool loc_diff = (p.location != a.location);
        const bool ori_diff = (p.orientation != a.orientation);
        if (loc_diff) {
            pos_miss++;
        }
        if (ori_diff) {
            ori_miss++;
        }
        if (loc_diff || ori_diff) {
            node_miss++;
        }
        if (loc_diff && p.location >= 0 && a.location >= 0) {
            const int p_row = p.location / cols;
            const int p_col = p.location % cols;
            const int a_row = a.location / cols;
            const int a_col = a.location % cols;
            const int dr = p_row > a_row ? p_row - a_row : a_row - p_row;
            const int dc = p_col > a_col ? p_col - a_col : a_col - p_col;
            const int d = dr + dc;
            manhattan_sum += d;
            if (d > manhattan_max) {
                manhattan_max = d;
                worst_agent = i;
            }
        }
    }

    straple::exec_trace::log_predict_quality(env->system_timestep, agents_total,
            compared, pos_miss, ori_miss, node_miss,
            manhattan_sum, manhattan_max, worst_agent);

    // Накапливаем round в глобальный sink (atexit перепишет out.json и
    // допишет туда массивы по аналогии с plannerTimes/etc).
    straple::predict_quality::record_round(env->system_timestep, agents_total,
            compared, pos_miss, ori_miss, node_miss,
            manhattan_sum, manhattan_max, worst_agent);

    if (stderr_enabled) {
        const double pos_pct = compared > 0
                ? (100.0 * static_cast<double>(pos_miss) / static_cast<double>(compared))
                : 0.0;
        const double node_pct = compared > 0
                ? (100.0 * static_cast<double>(node_miss) / static_cast<double>(compared))
                : 0.0;
        const double mh_avg = compared > 0
                ? (static_cast<double>(manhattan_sum) / static_cast<double>(compared))
                : 0.0;
        LOG(EXEC, DEBUG,
            "[predict] tick=", env->system_timestep, " N=", agents_total,
            " cmp=", compared, " pos_miss=", pos_miss, "(", pos_pct, "%) ",
            "node_miss=", node_miss, "(", node_pct, "%) ori_miss=", ori_miss,
            " mh_avg=", mh_avg, " mh_max=", manhattan_max,
            " worst_agent=", worst_agent);
    }
}

// =====================================================================
// DEFAULT executor trace wrappers — observation only, не меняют логику
// DefaultPlanner::execute_*. Активируются env LORR_EXECUTOR_TRACE.
// Reason'ы беднее SMART-варианта (нет доступа к внутреннему TPG), но дают
// сравнимую картину GO/STOP rate, fw_blocked, staged_empty, cell_occupant.
// =====================================================================

void trace_default_next_command(SharedEnvironment *env,
                                const std::vector<ExecutionCommand> &agent_command) {
    if (!straple::exec_trace::enabled() || env == nullptr) {
        return;
    }
    const int n = env->num_of_agents;
    if (n <= 0) {
        return;
    }
    const int rows = env->rows;
    const int cols = env->cols;
    const int map_size = rows * cols;
    const int moves[4] = {1, cols, -1, -cols};
    std::vector<int> cell_occupant(static_cast<size_t>(map_size), -1);
    for (int i = 0; i < n; i++) {
        const int loc = env->system_states[i].location;
        if (loc >= 0 && loc < map_size && cell_occupant[loc] == -1) {
            cell_occupant[loc] = i;
        }
    }

    int go_count = 0;
    int stop_count = 0;
    int fw_blocked = 0;
    int empty_staged_count = 0;
    const int tick = env->system_timestep;

    for (int i = 0; i < n; i++) {
        const int loc = env->system_states[i].location;
        const int ori = env->system_states[i].orientation;
        const bool has_staged = i < static_cast<int>(env->staged_actions.size())
                && !env->staged_actions[i].empty();
        const int staged_size = (i < static_cast<int>(env->staged_actions.size()))
                ? static_cast<int>(env->staged_actions[i].size())
                : 0;
        const int action_req_v = has_staged
                ? static_cast<int>(env->staged_actions[i].front())
                : static_cast<int>(Action::NA);

        int next_loc = -1;
        int occupant = -1;
        const char *command_str = "STOP";
        const char *reason = "default_unknown";

        if (i < static_cast<int>(agent_command.size())
                && agent_command[i] == ExecutionCommand::GO) {
            go_count++;
            command_str = "GO";
            if (!has_staged) {
                reason = "go_empty";
            } else if (env->staged_actions[i].front() == Action::FW) {
                reason = "go_fw";
                if (ori >= 0 && ori < 4) {
                    next_loc = loc + moves[ori];
                    if (next_loc >= 0 && next_loc < map_size) {
                        occupant = cell_occupant[next_loc];
                    }
                }
            } else if (env->staged_actions[i].front() == Action::W) {
                reason = "go_wait";
            } else {
                reason = "go_rotation";
            }
        } else {
            stop_count++;
            command_str = "STOP";
            if (!has_staged) {
                reason = "staged_empty";
                empty_staged_count++;
            } else if (env->staged_actions[i].front() == Action::FW) {
                fw_blocked++;
                if (ori < 0 || ori >= 4) {
                    reason = "rotation_invalid";
                } else {
                    next_loc = loc + moves[ori];
                    if (next_loc < 0 || next_loc >= map_size) {
                        reason = "out_of_bounds";
                    } else {
                        occupant = cell_occupant[next_loc];
                        reason = (occupant >= 0) ? "default_blocked_occupant" : "default_blocked_tpg";
                    }
                }
            } else {
                reason = "rotation_stopped";
            }
        }

        // tpg_front_at_next = -2 (unknown) — у DEFAULT нет видимости TPG.
        straple::exec_trace::log_robot(tick, i, loc, ori, action_req_v,
                command_str, reason, /*blocked_count=*/-1, staged_size,
                next_loc, /*tpg_front=*/-2, occupant);
    }

    straple::exec_trace::log_tick(tick, n, go_count, stop_count,
            fw_blocked, /*swap_detected=*/0, empty_staged_count);
}

void trace_default_process_new_plan(SharedEnvironment *env,
                                    const Plan &plan_struct,
                                    const std::vector<std::vector<Action>> &staged_actions,
                                    int window_size) {
    if (!straple::exec_trace::enabled() || env == nullptr) {
        return;
    }
    const int n = env->num_of_agents;
    if (n <= 0) {
        return;
    }
    int max_plan_length = 0;
    int empty_plan_count = 0;
    for (int i = 0; i < n && i < static_cast<int>(plan_struct.actions.size()); i++) {
        const int len = static_cast<int>(plan_struct.actions[i].size());
        if (len > max_plan_length) {
            max_plan_length = len;
        }
        if (len == 0) {
            empty_plan_count++;
        }
    }
    int empty_staged = 0;
    for (int i = 0; i < n && i < static_cast<int>(staged_actions.size()); i++) {
        if (staged_actions[i].empty()) {
            empty_staged++;
        }
    }
    straple::exec_trace::log_plan(env->system_timestep, n, max_plan_length,
            window_size, /*mcp_iters=*/window_size, empty_staged, empty_plan_count);
}

// Forward declaration: run_micro_solver определён ниже, используется из
// process_new_plan_micro выше по тексту (порядок: solver-определение →
// process_new_plan_micro → next_command_micro_planner).
//
// Возвращает horizon-матрицу [agent][depth_step] → ActionType.
//   - PIBT: один тик, поэтому row.size() == 1.
//   - EPIBT-семейство: get_action_horizon() — depth тиков (epibt_depth из
//     конфига, обычно 3).
//   - Не поддерживаемые planner'ы (CAUSAL_PIBT/PIBT_TF/DEFAULT) → пустые
//     row'ы → process_new_plan_micro запишет W.
[[nodiscard]] std::vector<std::vector<straple::ActionType>>
run_micro_solver(SharedEnvironment *env,
                 straple::World &robots,
                 const std::vector<::State> &roll,
                 TimePoint end_time,
                 straple::PlannerType pt);

// Side-channel pointer на Simulator::staged_actions. Заполняется в
// process_new_plan_micro (там у нас валидная ссылка), используется в
// next_command_micro_planner для прямой записи per-tick плана.
// Подробное обоснование — в комментарии к next_command_micro_planner.
std::vector<std::vector<::Action>> *g_simulator_staged_ptr = nullptr;

// Persistent state для EPIBTX_MICRO inheritance между тиками.
//   - g_micro_prev_desires[r] = desires solver'а с предыдущего тика.
//   - g_micro_prev_loc[r], g_micro_prev_ori[r] = snapshot location/orientation
//     на предыдущем тике (для shift detection).
//   - g_micro_prev_n = num_of_agents на предыдущем тике (drop при изменении).
//   - g_micro_prev_tick = system_timestep предыдущего тика (drop при gap).
// Сбрасывается когда:
//   - первый тик (g_micro_prev_tick == -1),
//   - tick gap != 1 (планинг round пропустил тики),
//   - num_of_agents изменился.
std::vector<uint32_t> g_micro_prev_desires;
std::vector<int> g_micro_prev_loc;
std::vector<int> g_micro_prev_ori;
int g_micro_prev_n = 0;
int g_micro_prev_tick = -1;

// ── Execution-side MovementHeatmap collector (stuck_collect_mode==1) ──────────
// Наполняет get_movement_heatmap() из РЕАЛЬНОГО состояния исполнения
// (env->system_states) на main-потоке, один раз на реальный тик. Рабочий путь
// для STEP: planner-side commit (stuck_collect_mode==0) в STEP пустой (async-
// воркер не двигает g_epibtx_debug_tick → stamp-gate begin_commit залипает).
//
// ЧТО копим — по stuck_signal_mode за тик на клетку агента (не в delay):
//   0 WAIT     — агент исполнил WAIT (loc+ori+counter не изменились с прошлого
//                тика). Отличает WAIT от mid-primitive (F/R/C тикают counter при
//                той же loc — это прогресс) и от завершения хода (меняется loc/
//                ori). «Где буксуют» (как офлайн src/heatmap.cpp).
//   1 PRESENCE — КАЖДЫЙ активный агент → его клетка. Плотность присутствия
//                (traffic): «где толпа» → уводим маршруты в обход.
//   2 MOVEMENT — агент, который СДВИНУЛСЯ за тик → его клетка. Плотность ПОТОКА
//                (где реально едут).
//
// NB: цель агента на executor-стороне НЕДОСТУПНА (exec_env синкается без
// task_manager → curr_task_schedule/goal_locations пусты), поэтому at-goal gate
// и noprogress тут не применяются.
//
// Race-free: коллектор пишет в WRITE-буфер (badness_) на main-потоке; apply
// (get_smart_dist) на async-воркере читает READ-буфер (published_). publish()
// (badness_→published_) вызывается когда воркер idle: в STEP — из
// AsyncStepPlanner::launch, иначе — здесь в конце (всё на main-потоке).

// LORR_STEP_LEAD_TICKS=X — lead-time (в тиках) для PlannerMode::LEAD_STEP: async
// worker запускается за X тиков ДО step boundary (на тике boundary−X), предсказывает
// состояние агентов на X тиков вперёд (к boundary) и планирует горизонт этого
// boundary. Clamp в [0, action_cost].
//   X=0            → синхронный solve на ФАКТИЧЕСКОМ состоянии boundary (≡ SYNC_STEP);
//   X=action_cost  → launch на прошлом boundary, предсказание на весь период (≡ STEP);
//   0<X<action_cost→ промежуток: worker получает ~X·action_time бюджета (больше, чем
//                    per-tick move-budget у SYNC_STEP), при этом снапшот предсказан
//                    лишь на X тиков (точнее, чем полный period-predict у STEP).
// unset → action_cost (безопасный STEP-эквивалентный дефолт; для эксперимента X
// задаётся явно). Период boundary наследуется из step_boundary_period (при дефолте
// = action_cost); lead-ось рассчитана на period == action_cost — LORR_STEP_PERIOD в
// связке с LEAD_STEP не задавать (меняется только момент launch и глубина предсказания).
// Определена здесь (а не рядом со step_boundary_period), т.к. worker-aware гейты
// heatmap/dyn_gg ниже используют её раньше по тексту.
[[nodiscard]] int step_lead_ticks(int action_cost) {
    // Источник — config planner.step_lead_ticks (kDefaults -1 = не задан → ac ≡ STEP;
    // env LORR_STEP_LEAD_TICKS парсится в config.cpp поверх kDefaults). Именно config,
    // а не прямой getenv: eval env не передаёт — сабмит LEAD(X) настраивается kDefaults.
    const int raw = straple::get_config().planner.step_lead_ticks;
    const int ac = std::max(1, action_cost);
    if (raw < 0) {
        return ac;
    }
    // Lead намеренно ограничен [0, action_cost]: worker стартует за lead тиков до
    // boundary и предсказывает ровно lead вперёд, а дальше одного примитивного
    // периода модель не катит. Поэтому LORR_STEP_LEAD_TICKS > action_cost ТИХО
    // эквивалентен STEP (lead=action_cost). ВАЖНО при свипах: все значения >
    // action_cost дают ИДЕНТИЧНЫЙ прогон (== STEP) — не считать их разными точками.
    // Напр. на fulfill-A action_cost=5 → LEAD 5..10 суть один и тот же STEP.
    if (raw > ac) {
        static bool warned = false;
        if (!warned) {
            warned = true;
            LOG(EXEC, DEBUG, "[step_lead_ticks] LORR_STEP_LEAD_TICKS=", raw,
                    " > action_cost=", ac, " → clamped to ", ac,
                    " (эквивалентно STEP; значения >action_cost дают идентичный прогон)");
        }
    }
    return std::max(0, std::min(ac, raw));
}

// async STEP-worker активен ⟺ mode==STEP, либо mode==LEAD_STEP при lead>=1
// (lead==0 идёт синхронно, воркера нет). Нужен для worker-aware гейтов heatmap/dyn_gg.
[[nodiscard]] inline bool planner_has_async_step_worker(
        straple::PlannerMode mode, int action_cost) {
    if (mode == straple::PlannerMode::STEP) {
        return true;
    }
    if (mode == straple::PlannerMode::LEAD_STEP) {
        return step_lead_ticks(action_cost) >= 1;
    }
    return false;
}

void collect_movement_heatmap_from_execution(SharedEnvironment *env) {
    if (env == nullptr) {
        return;
    }
    const auto &cfg = straple::get_config().planner.epibtx;
    const bool map_random = straple::get_map_type() == straple::MapType::RANDOM;
    // Аддитивный movement-heatmap (stuck) — execution-side только при collect_mode==1.
    const bool stuck_active = cfg.stuck_lambda > 0.0 && cfg.stuck_collect_mode == 1u
                              && (!cfg.stuck_random_only || map_random);
    // DynamicHeuristicMatrix (congestion-Дейкстра) тоже питается этим heatmap'ом
    // и всегда execution-side (worker-recompute читает published_). На IRON_HARVEST
    // вырублен (см. dijkstra-recompute gate) → не копим heatmap зря ради него.
    const bool dijkstra_active =
            straple::config::dijkstra_lambda_for_map(cfg, straple::get_map_type()) > 0.0
                                 && straple::get_map_type() != straple::MapType::IRON_HARVEST;
    // scheduler-DHM (TOPK_HUNGARIAN_GREEDY congestion-cost) питается тем же heatmap'ом
    // и читает published_ на потоке-владельце — поэтому коллектор должен работать (и
    // публиковать в не-STEP режимах ниже) и когда EPIBTX-флаги off, но scheduler-DHM on.
    const auto &sch = straple::get_config().scheduler;
    const bool sched_dhm_active =
            sch.type == straple::SchedulerType::TOPK_HUNGARIAN_GREEDY
            && sch.topk_hungarian_greedy.dhm_lambda > 0.0
            && straple::get_map_type() != straple::MapType::IRON_HARVEST
            && (!sch.topk_hungarian_greedy.dhm_random_only || map_random);
    // Heat-priority (динамический приоритет из heatmap в recompute_order_and_power)
    // читает тот же published_-снапшот → heatmap нужен и под этот λ.
    const bool heat_priority_active = cfg.heat_priority_lambda > 0.0
                                      && (!cfg.heat_priority_random_only || map_random);
    // Dynamic GG (направленный flow-слой) — СВОЙ аккумулятор (get_dynamic_gg()),
    // питается executed FORWARD-ходами (prev-loc снапшот ниже общий с heatmap).
    // Гейт только на реактивные λ: anticipatory-слагаемое берётся из TrafficFlow
    // на worker'е и executed-поток ему не нужен. STEP-only: rebuild_penalty
    // живёт в worker_loop — в остальных режимах сбор был бы мёртвым расходом.
    const straple::PlannerMode dyn_gg_mode = straple::get_config().planner.mode;
    const bool dyn_gg_active =
            (cfg.dyn_gg_usage_lambda > 0.0 || cfg.dyn_gg_contra_lambda > 0.0)
            && planner_has_async_step_worker(dyn_gg_mode, std::max(1, env->max_counter))
            && straple::get_map_type() != straple::MapType::IRON_HARVEST
            && (!cfg.dyn_gg_random_only || map_random
                || (cfg.dyn_gg_warehouse
                    && straple::get_map_type() == straple::MapType::WAREHOUSE));
    // GoalRows-DHM (congestion-режим направленного per-goal HM, iron): worker
    // перестраивает строки с penalty из этого heatmap'а → коллектор должен
    // работать НА iron (прочие DHM-пути его там глушат). Гейт по config+карте
    // (без get_hm() — коллектор может дёрнуться до init бэкенда).
    const auto &hm_cfg = straple::get_config().heuristic_matrix;
    const bool goal_rows_dhm_active =
            hm_cfg.goal_rows_dhm_lambda > 0.0 && hm_cfg.goal_rows
            && straple::get_map_type() == straple::MapType::IRON_HARVEST;
    const bool heat_active =
            stuck_active || dijkstra_active || sched_dhm_active || heat_priority_active
            || goal_rows_dhm_active;
    if (!heat_active && !dyn_gg_active) {
        return;  // ни одна фича не активна на этой карте → не копим зря
    }

    straple::MovementHeatmap &heatmap = straple::get_movement_heatmap();
    // Тайминг main-thread стоимости (decay O(map_size) + сбор O(agents)) на тик.
    const auto stuck_t_start = std::chrono::steady_clock::now();
    // Decay + stamp-gate ровно один раз на реальный тик. У каждого аккумулятора
    // свой stamp; каждый цикл и publish ниже гейтятся СВОИМ флагом, поэтому
    // рассинхрон stamp'ов (например planner-side collect_mode==0 двигает stamp
    // heatmap'а независимо) безопасен.
    const bool heat_committed = heat_active
            && heatmap.begin_commit(env->system_timestep, straple::get_map().get_size(),
                                    cfg.stuck_decay, cfg.stuck_decay_mode);
    const bool flow_committed = dyn_gg_active
            && straple::get_dynamic_gg().begin_commit(
                    env->system_timestep, straple::get_map().get_size(), cfg.dyn_gg_decay);
    if (!heat_committed && !flow_committed) {
        return;  // этот тик уже закоммичен (повторный вызов next_command)
    }

    const uint32_t signal_mode = cfg.stuck_signal_mode;
    const uint32_t add_mode = cfg.stuck_add_mode;
    const float cap = static_cast<float>(cfg.stuck_cap);
    const uint32_t radius = cfg.stuck_radius;
    const float radius_falloff = static_cast<float>(cfg.stuck_radius_falloff);
    const double streak_scale = cfg.stuck_streak_scale;
    const double streak_cap = cfg.stuck_streak_cap;
    const int n = env->num_of_agents;
    const int state_count = static_cast<int>(env->system_states.size());
    const int count = std::min(n, state_count);
    const float weight = static_cast<float>(cfg.stuck_wait_weight);
    const int cols = env->cols;
    const int rows = env->rows;
    const std::vector<int> &obstacle_map = env->map;
    const int map_cells = static_cast<int>(obstacle_map.size());

    // Spatial-spread форма heat-разлёта. Mode/radius/sigma фиксированы на процесс
    // (env читается на старте) → offset+вес ядра считаем один раз. Mode 0 (default)
    // и mode 4 (BFS) таблицу не используют. Центр (0,0) входит в ядро с весом 1.
    const uint32_t spread_mode = cfg.stuck_spread_mode;
    const float spread_sigma = static_cast<float>(cfg.stuck_spread_sigma);
    const bool spread_mass_normalize = cfg.stuck_spread_mass_normalize;
    static std::vector<int> spread_off_dr;
    static std::vector<int> spread_off_dc;
    static std::vector<float> spread_off_w;
    static bool spread_kernel_inited = false;
    if (!spread_kernel_inited) {
        spread_kernel_inited = true;
        if (spread_mode == 1u || spread_mode == 2u || spread_mode == 3u) {
            const int kernel_radius = static_cast<int>(radius);
            const bool eight_connected = (spread_mode == 2u || spread_mode == 3u);
            const float sigma = spread_sigma > 0.0f ? spread_sigma : 1.0f;
            const float two_sigma_sq = 2.0f * sigma * sigma;
            float weight_sum = 0.0f;
            for (int d_row = -kernel_radius; d_row <= kernel_radius; d_row++) {
                for (int d_col = -kernel_radius; d_col <= kernel_radius; d_col++) {
                    const int abs_row = d_row < 0 ? -d_row : d_row;
                    const int abs_col = d_col < 0 ? -d_col : d_col;
                    const int ring = eight_connected
                            ? (abs_row > abs_col ? abs_row : abs_col)
                            : (abs_row + abs_col);
                    if (ring > kernel_radius) {
                        continue;
                    }
                    float kernel_weight;
                    if (spread_mode == 3u) {
                        kernel_weight = std::exp(
                                -static_cast<float>(d_row * d_row + d_col * d_col)
                                / two_sigma_sq);
                    } else {
                        kernel_weight = 1.0f;
                        for (int step = 0; step < ring; step++) {
                            kernel_weight *= radius_falloff;
                        }
                    }
                    spread_off_dr.push_back(d_row);
                    spread_off_dc.push_back(d_col);
                    spread_off_w.push_back(kernel_weight);
                    weight_sum += kernel_weight;
                }
            }
            if (spread_mass_normalize && weight_sum > 0.0f) {
                for (float &kernel_weight : spread_off_w) {
                    kernel_weight /= weight_sum;
                }
            }
        }
    }
    // BFS-геодезический разлёт (mode 4): heat течёт по СВОБОДНЫМ клеткам до глубины
    // radius, вес falloff^depth — стена останавливает BFS (нет wall-bleed). Stamp
    // растёт per-emit; коллектор — main thread, статики без гонки.
    static std::vector<uint32_t> spread_bfs_stamp;
    static uint32_t spread_bfs_gen = 0u;
    static std::vector<int> spread_bfs_frontier;
    static std::vector<int> spread_bfs_next;
    if (spread_mode == 4u &&
            static_cast<int>(spread_bfs_stamp.size()) != map_cells) {
        spread_bfs_stamp.assign(static_cast<size_t>(map_cells), 0u);
    }

    // Эмиссия вклада в клетку loc0 (0-based). Mode 0 — байт-в-байт shipped (центр +
    // опц. 4 орто-соседа). Mode 1-3 — прекомпьют-ядро; mode 4 — BFS-геодезический.
    auto emit = [&](int loc0, float contribution) {
        if (spread_mode == 0u) {
            heatmap.accumulate(static_cast<uint32_t>(loc0) + 1u, contribution, add_mode, cap);
            if (radius >= 1u && radius_falloff > 0.0f && cols > 0) {
                const int col = loc0 % cols;
                const int row = loc0 / cols;
                const float neighbor_w = contribution * radius_falloff;
                const int neighbors[4] = {col > 0 ? loc0 - 1 : -1,
                                          col < cols - 1 ? loc0 + 1 : -1,
                                          row > 0 ? loc0 - cols : -1,
                                          row < rows - 1 ? loc0 + cols : -1};
                for (const int neighbor : neighbors) {
                    if (neighbor >= 0 && neighbor < map_cells &&
                            obstacle_map[static_cast<size_t>(neighbor)] == 0) {
                        heatmap.accumulate(static_cast<uint32_t>(neighbor) + 1u,
                                           neighbor_w, add_mode, cap);
                    }
                }
            }
            return;
        }
        if (cols <= 0) {
            heatmap.accumulate(static_cast<uint32_t>(loc0) + 1u, contribution, add_mode, cap);
            return;
        }
        const int col = loc0 % cols;
        const int row = loc0 / cols;
        if (spread_mode == 4u) {
            heatmap.accumulate(static_cast<uint32_t>(loc0) + 1u, contribution, add_mode, cap);
            if (radius >= 1u && radius_falloff > 0.0f && !spread_bfs_stamp.empty()) {
                spread_bfs_gen++;
                if (spread_bfs_gen == 0u) {
                    std::fill(spread_bfs_stamp.begin(), spread_bfs_stamp.end(), 0u);
                    spread_bfs_gen = 1u;
                }
                spread_bfs_frontier.clear();
                spread_bfs_frontier.push_back(loc0);
                spread_bfs_stamp[static_cast<size_t>(loc0)] = spread_bfs_gen;
                float ring_w = contribution;
                for (uint32_t depth = 1u; depth <= radius; depth++) {
                    ring_w *= radius_falloff;
                    spread_bfs_next.clear();
                    for (const int cur : spread_bfs_frontier) {
                        const int cur_col = cur % cols;
                        const int cur_row = cur / cols;
                        const int nb[4] = {cur_col > 0 ? cur - 1 : -1,
                                           cur_col < cols - 1 ? cur + 1 : -1,
                                           cur_row > 0 ? cur - cols : -1,
                                           cur_row < rows - 1 ? cur + cols : -1};
                        for (const int nbr : nb) {
                            if (nbr < 0 || nbr >= map_cells) {
                                continue;
                            }
                            if (obstacle_map[static_cast<size_t>(nbr)] != 0) {
                                continue;
                            }
                            if (spread_bfs_stamp[static_cast<size_t>(nbr)] == spread_bfs_gen) {
                                continue;
                            }
                            spread_bfs_stamp[static_cast<size_t>(nbr)] = spread_bfs_gen;
                            heatmap.accumulate(static_cast<uint32_t>(nbr) + 1u,
                                               ring_w, add_mode, cap);
                            spread_bfs_next.push_back(nbr);
                        }
                    }
                    std::swap(spread_bfs_frontier, spread_bfs_next);
                }
            }
            return;
        }
        if (spread_off_dr.empty()) {
            heatmap.accumulate(static_cast<uint32_t>(loc0) + 1u, contribution, add_mode, cap);
            return;
        }
        for (size_t k = 0; k < spread_off_dr.size(); k++) {
            const int n_row = row + spread_off_dr[k];
            const int n_col = col + spread_off_dc[k];
            if (n_row < 0 || n_row >= rows || n_col < 0 || n_col >= cols) {
                continue;
            }
            const int neighbor = n_row * cols + n_col;
            if (neighbor < 0 || neighbor >= map_cells) {
                continue;
            }
            if (obstacle_map[static_cast<size_t>(neighbor)] != 0) {
                continue;
            }
            heatmap.accumulate(static_cast<uint32_t>(neighbor) + 1u,
                               contribution * spread_off_w[k], add_mode, cap);
        }
    };

    // prev-snapshot + streak (подряд тиков WAIT в одной клетке) для WAIT/MOVEMENT.
    static std::vector<int> stuck_prev_loc;
    static std::vector<int> stuck_prev_ori;
    static std::vector<int> stuck_prev_counter;
    static std::vector<int> stuck_streak;
    static int stuck_prev_tick = -1;
    static int stuck_prev_n = 0;
    if (static_cast<int>(stuck_streak.size()) != n) {
        stuck_streak.assign(static_cast<size_t>(n), 0);
    }

    // Диагностика наполнения (LORR_EPIBTX_STUCK_DEBUG=1). Снять после верификации.
    static bool dbg_inited = false;
    static bool dbg_on = false;
    static long long dbg_total_us = 0;   // суммарное main-thread время сбора
    static long long dbg_max_us = 0;     // пик за тик
    static long long dbg_calls = 0;      // число тиков сбора
    if (!dbg_inited) {
        dbg_inited = true;
        const char *p = std::getenv("LORR_EPIBTX_STUCK_DEBUG");
        dbg_on = (p != nullptr && p[0] != '\0' && p[0] != '0');
    }
    long long adds_this_tick = 0;
    long long c_locneg = 0, c_indelay = 0, c_moved = 0, c_progress = 0;

    const bool prev_ok = (stuck_prev_tick >= 0)
            && (stuck_prev_tick + 1 == env->system_timestep)
            && (stuck_prev_n == n)
            && (static_cast<int>(stuck_prev_loc.size()) == n);
    const bool need_prev = (signal_mode != 1u);  // WAIT/MOVEMENT нужен прошлый тик

    if (heat_committed && weight > 0.0f && (!need_prev || prev_ok)) {
        for (int i = 0; i < count; i++) {
            const ::State &s = env->system_states[static_cast<size_t>(i)];
            const int loc = s.location;
            if (loc < 0) {
                c_locneg++;
                stuck_streak[static_cast<size_t>(i)] = 0;
                continue;
            }
            if (s.delay.inDelay) {
                c_indelay++;
                stuck_streak[static_cast<size_t>(i)] = 0;
                continue;  // вынужденный простой из-за delay, не затор/трафик
            }
            if (signal_mode == 1u) {
                emit(loc, weight);  // PRESENCE: каждый активный агент
                adds_this_tick++;
                continue;
            }
            const bool loc_same = (loc == stuck_prev_loc[static_cast<size_t>(i)]);
            if (signal_mode == 2u) {
                if (!loc_same) {
                    emit(loc, weight);  // MOVEMENT: сдвинулся
                    adds_this_tick++;
                    c_moved++;
                } else {
                    c_progress++;
                }
                continue;
            }
            // signal_mode == 0: WAIT (loc+ori+counter неизменны).
            const bool ori_same = (s.orientation == stuck_prev_ori[static_cast<size_t>(i)]);
            const bool counter_same =
                    (s.counter.count == stuck_prev_counter[static_cast<size_t>(i)]);
            if (loc_same && ori_same && counter_same) {
                stuck_streak[static_cast<size_t>(i)]++;
                float effective_weight = weight;
                if (streak_scale > 0.0) {
                    const double extra = std::min(
                            static_cast<double>(stuck_streak[static_cast<size_t>(i)] - 1),
                            streak_cap);
                    effective_weight = static_cast<float>(weight * (1.0 + streak_scale * extra));
                }
                emit(loc, effective_weight);
                adds_this_tick++;
            } else {
                stuck_streak[static_cast<size_t>(i)] = 0;
                if (!loc_same) {
                    c_moved++;
                } else {
                    c_progress++;  // ori/counter изменились = ход в процессе/поворот
                }
            }
        }
    }

    // Направленный executed-поток для Dynamic GG: агент сдвинулся на СОСЕДНЮЮ
    // клетку → завершил FORWARD из prev-клетки в направлении хода. Несмежные
    // скачки (ре-инжект и т.п.) и delay-простой отбрасываем. Собственный
    // аккумулятор (flow_[cell][dir]), prev-снапшот общий с heatmap-циклом.
    if (flow_committed && prev_ok && cols > 0) {
        straple::DynamicGraphGuidance &dyn_gg = straple::get_dynamic_gg();
        for (int i = 0; i < count; i++) {
            const ::State &s = env->system_states[static_cast<size_t>(i)];
            const int loc = s.location;
            const int prev = stuck_prev_loc[static_cast<size_t>(i)];
            if (loc < 0 || prev < 0 || loc == prev || s.delay.inDelay) {
                continue;
            }
            const int diff = loc - prev;
            const int prev_col = prev % cols;
            uint32_t move_dir;
            if (diff == 1 && prev_col + 1 < cols) {
                move_dir = 0u;  // EAST (+col)
            } else if (diff == cols) {
                move_dir = 1u;  // SOUTH (+row)
            } else if (diff == -1 && prev_col > 0) {
                move_dir = 2u;  // WEST (-col)
            } else if (diff == -cols) {
                move_dir = 3u;  // NORTH (-row)
            } else {
                continue;  // не одноклеточный ортогональный переход
            }
            dyn_gg.add_flow(static_cast<uint32_t>(prev) + 1u, move_dir, 1.0f);
        }
    }

    // Публикуем snapshot для apply. В STEP это делает AsyncStepPlanner::launch
    // (когда воркер idle) — здесь НЕ публикуем, иначе гонка с читающим воркером.
    // LEAD_STEP (lead>=1) тоже гонит async worker через тот же launch → публикацию
    // тут пропускаем (worker публикует). LEAD_STEP(lead=0) идёт синхронно как
    // SYNC_STEP — воркера НЕТ, поэтому heatmap надо публиковать здесь (иначе
    // синхронный solve читает пустой published_ → DHM/stuck слепнут; критично при
    // dijkstra_lambda>0 / stuck_lambda>0). В остальных режимах (SYNC_STEP/TICK/
    // DEFAULT) воркера нет → публикуем тут.
    const straple::PlannerMode heat_publish_mode = straple::get_config().planner.mode;
    if (!planner_has_async_step_worker(heat_publish_mode, std::max(1, env->max_counter))) {
        if (heat_active) {
            heatmap.publish();
        }
    }

    stuck_prev_loc.assign(static_cast<size_t>(n), -1);
    stuck_prev_ori.assign(static_cast<size_t>(n), -1);
    stuck_prev_counter.assign(static_cast<size_t>(n), -1);
    for (int i = 0; i < count; i++) {
        const ::State &s = env->system_states[static_cast<size_t>(i)];
        stuck_prev_loc[static_cast<size_t>(i)] = s.location;
        stuck_prev_ori[static_cast<size_t>(i)] = s.orientation;
        stuck_prev_counter[static_cast<size_t>(i)] = s.counter.count;
    }
    stuck_prev_tick = env->system_timestep;
    stuck_prev_n = n;

    // SPEED-логирование (LORR_EPIBTX_STUCK_DEBUG=1): main-thread стоимость сбора
    // (decay O(map_size) + цикл O(agents) + snapshot) — критично на больших
    // картах (fulfill ~70k клеток × 30k тиков). collect_us — этот тик, avg/max —
    // агрегат, total_ms — суммарно за прогон. Время planner-solve (worker) —
    // отдельно в CSV planner.epibtx.solve_ms_avg.
    if (dbg_on) {
        const auto stuck_t_end = std::chrono::steady_clock::now();
        const long long stuck_us = std::chrono::duration_cast<std::chrono::microseconds>(
                stuck_t_end - stuck_t_start).count();
        dbg_total_us += stuck_us;
        dbg_calls++;
        if (stuck_us > dbg_max_us) {
            dbg_max_us = stuck_us;
        }
        if (env->system_timestep % 500 == 0) {
            const long long avg_us = dbg_calls > 0 ? dbg_total_us / dbg_calls : 0;
            LOG(EXEC, DEBUG,
                "[stuck-collect t=", env->system_timestep, "] sig=", signal_mode,
                " n=", n, " mapcells=", straple::get_map().get_size(),
                " prev_ok=", prev_ok ? 1 : 0, " added=", adds_this_tick,
                " peak~", heatmap.peak(), " | SPEED collect_us=", stuck_us,
                " avg=", avg_us, " max=", dbg_max_us, " total_ms=", dbg_total_us / 1000,
                " | locneg=", c_locneg, " indelay=", c_indelay, " moved=", c_moved,
                " progress=", c_progress, " lam=", cfg.stuck_lambda,
                " dec=", cfg.stuck_decay, " post=", cfg.stuck_post_compress ? 1 : 0);
        }
    }
}

std::vector<std::vector<straple::ActionType>>
run_micro_solver(SharedEnvironment *env,
                 straple::World &robots,
                 const std::vector<::State> &roll,
                 TimePoint end_time,
                 straple::PlannerType pt) {
    namespace bridge = straple::bridge::detail;
    const int n = env->num_of_agents;
    std::vector<std::vector<straple::ActionType>> horizon(static_cast<size_t>(n));
    if (n <= 0) {
        return horizon;
    }
    std::vector<uint32_t> epibt_seed(static_cast<size_t>(n), 0);
    const int timestep = roll.empty() ? 0 : roll[0].timestep;

    // PIBT — у него нет horizon-понятия, get_actions() это один шаг.
    // Заворачиваем 1 действие на агента в одноэлементную row.
    if (pt == straple::PlannerType::PIBT) {
        straple::PIBT solver(robots, end_time);
        solver.solve();
        const std::vector<straple::ActionType> single_actions = solver.get_actions();
        for (int i = 0; i < n; i++) {
            const size_t ui = static_cast<size_t>(i);
            if (ui < single_actions.size()) {
                horizon[ui].push_back(single_actions[ui]);
            }
        }
        return horizon;
    }

    if (!bridge::planner_is_epibt_family(pt)) {
        // CAUSAL_PIBT / PIBT_TF / DEFAULT — micro_planner-режим их не
        // поддерживает (CAUSAL_PIBT держит persistent state Environment,
        // конструируется из SharedEnvironment, не из World — разный пайплайн).
        // На таких planner'ах оставляем horizon пустым → process_new_plan_micro
        // запишет W. Это безопасно (агент стоит, ActionModel разрулит
        // конфликты), хоть и не оптимально для throughput'а.
        return horizon;
    }

    // EPIBT-семейство. Идентично переключателю в plan_paths_epibt_family()
    // (planner_dispatch.cpp): берём полную horizon-матрицу [agent][depth].
    // Без полного horizon'а planner пишет в reservation table на N тиков
    // вперёд, но без пост-обработки коллизий первый primitive часто
    // невалидный (F в obstacle / F в чужого агента / physical-dependency
    // cycle). horizon-матрица — это согласованный план на depth тиков, в
    // котором первый шаг гарантированно валиден.
    auto take_horizon = [&](auto &solver) {
        horizon = solver.get_action_horizon();
    };

    switch (pt) {
        // EPIBT/EPIBT_LNS/PEPIBT_LNS + EPIBTX-цепочка (EPIBTX/EPIBTX_LNS/
        // PEPIBTX/PEPIBTX_LNS) + MSEPIBTX/PMSEPIBTX обрабатываются единым
        // make_planner-диспатчем в default ниже (persistent reuse + op_inherit для
        // EPIBTX-цепочки, fresh для остального). Здесь остаются только типы с
        // уникальной per-tick логикой, не выражаемой фабрикой.
        case straple::PlannerType::EPIBTX_MICRO: {
            // LORR_MICRO_INHERIT=0 — отключить inheritance. Default = 1 (on).
            //
            // ИСТОРИЯ:
            //   - v1 inheritance via init seed: -31% (init Pass 2 trap).
            //   - v2 inheritance via post-init warm-up (try_apply_inherited):
            //     не ломает init invariant, безопасно. Default ON.
            //
            // Реализация v2:
            //   1. Constructor stores inherited_effective_ separately.
            //   2. EPIBTX::solve() даёт baseline solution.
            //   3. try_apply_inherited() — пробует switch desires[r] на
            //      inherited[r] для каждого agent, accepts только если
            //      score не падает. Безопасный hint.
            static const bool inherit_enabled = []() {
                const char *p = std::getenv("LORR_MICRO_INHERIT");
                if (p == nullptr || p[0] == '\0') {
                    return true;// default ON for v2
                }
                return p[0] != '0' || p[1] != '\0';
            }();
            // Inheritance: проверяем валидность persistent state.
            // - tick gap != 1 → drop (планинг round пропустил тики, state stale).
            // - n изменилось → drop (новая симуляция / agents added/removed).
            // - первый тик (g_micro_prev_tick == -1) → drop.
            const bool inheritance_valid =
                    inherit_enabled &&
                    (g_micro_prev_tick >= 0) &&
                    (g_micro_prev_tick + 1 == timestep) &&
                    (g_micro_prev_n == n) &&
                    (static_cast<int>(g_micro_prev_desires.size()) == n) &&
                    (static_cast<int>(g_micro_prev_loc.size()) == n) &&
                    (static_cast<int>(g_micro_prev_ori.size()) == n);
            // Single-thread EPIBTX_MICRO: double EPIBTX::solve (= baseline
            // EPIBTX dispatch behaviour) для guaranteed parity с baseline.
            //
            // Inheritance via post-init warm-up (NEW v2 approach):
            //   1. Constructor стораит inherited_effective_ separate.
            //   2. EPIBTX::solve дважды (baseline-quality).
            //   3. solver.try_apply_inherited() — пробует switch на inherited
            //      где не падает score.
            // Это безопасный warm-start без ломания init Pass 2 invariant.
            // Default ON (inherit_enabled=true) если inheritance_valid.
            if (inheritance_valid) {
                straple::EPIBTX_MICRO solver(robots, end_time, epibt_seed,
                                              g_micro_prev_desires,
                                              g_micro_prev_loc, g_micro_prev_ori);
                solver.solve();
                solver.solve();
                solver.try_apply_inherited();// post-init warm-up
                take_horizon(solver);
                g_micro_prev_desires = solver.get_desires();
            } else {
                straple::EPIBTX_MICRO solver(robots, end_time, epibt_seed);
                solver.solve();
                solver.solve();
                take_horizon(solver);
                g_micro_prev_desires = solver.get_desires();
            }
            // Snapshot location/orientation для следующего тика.
            g_micro_prev_loc.assign(static_cast<size_t>(n), 0);
            g_micro_prev_ori.assign(static_cast<size_t>(n), 0);
            for (int i = 0; i < n; i++) {
                const size_t ui = static_cast<size_t>(i);
                if (ui < env->system_states.size()) {
                    g_micro_prev_loc[ui] = env->system_states[ui].location;
                    g_micro_prev_ori[ui] = env->system_states[ui].orientation;
                }
            }
            g_micro_prev_n = n;
            g_micro_prev_tick = timestep;
            break;
        }
        case straple::PlannerType::PEPIBTX_MICRO_LNS: {
            // Параллельный portfolio для per-tick режима с inheritance.
            // Master делает EPIBTX::solve + try_apply_inherited (post-init
            // warm-up). Threads клонируют master's solved state и делают
            // parallel_solve LNS.
            //
            // Inheritance в PEPIBTX_MICRO_LNS дала -11% (vs v5 без inheritance
            // -0.2%). Combined с parallel diversity, master's modified
            // baseline хуже для threads' LNS exploration.
            //
            // Default OFF. Single-thread EPIBTX_MICRO inheritance остаётся ON
            // (даёт +6%). Включить через LORR_MICRO_INHERIT_PARALLEL=1.
            static const bool pe_inherit_enabled = []() {
                const char *p = std::getenv("LORR_MICRO_INHERIT_PARALLEL");
                if (p == nullptr || p[0] == '\0') {
                    return false;// default OFF
                }
                return p[0] != '0' || p[1] != '\0';
            }();
            const bool pe_inheritance_valid =
                    pe_inherit_enabled &&
                    (g_micro_prev_tick >= 0) &&
                    (g_micro_prev_tick + 1 == timestep) &&
                    (g_micro_prev_n == n) &&
                    (static_cast<int>(g_micro_prev_desires.size()) == n) &&
                    (static_cast<int>(g_micro_prev_loc.size()) == n) &&
                    (static_cast<int>(g_micro_prev_ori.size()) == n);
            if (pe_inheritance_valid) {
                straple::PEPIBTX_MICRO_LNS solver(robots, end_time, epibt_seed,
                                                   g_micro_prev_desires,
                                                   g_micro_prev_loc, g_micro_prev_ori);
                solver.solve(0xC0FFEEULL);
                take_horizon(solver);
                g_micro_prev_desires = solver.get_desires();
            } else {
                straple::PEPIBTX_MICRO_LNS solver(robots, end_time, epibt_seed);
                solver.solve(0xC0FFEEULL);
                take_horizon(solver);
                g_micro_prev_desires = solver.get_desires();
            }
            g_micro_prev_loc.assign(static_cast<size_t>(n), 0);
            g_micro_prev_ori.assign(static_cast<size_t>(n), 0);
            for (int i = 0; i < n; i++) {
                const size_t ui = static_cast<size_t>(i);
                if (ui < env->system_states.size()) {
                    g_micro_prev_loc[ui] = env->system_states[ui].location;
                    g_micro_prev_ori[ui] = env->system_states[ui].orientation;
                }
            }
            g_micro_prev_n = n;
            g_micro_prev_tick = timestep;
            break;
        }
        case straple::PlannerType::TICK_DIJKSTRA: {
            // Per-tick Dijkstra с chain push встроенным в A*.
            // См. solution/readme/planners/tick_dijkstra.md.
            // Inheritance prev_action: передаём текущий sim tick — TD валидирует
            // что предыдущий solve был на tick-1 (см. Idea 1 в next_steps.md).
            straple::TICK_DIJKSTRA::set_sim_tick(env->system_timestep);
            straple::TICK_DIJKSTRA solver(robots, end_time, epibt_seed);
            solver.solve();
            take_horizon(solver);
            break;
        }
        default: {
            // Унифицированный диспатч EPIBTX-цепочки + EPIBT/MSEPIBTX/PMSEPIBTX
            // через make_planner — build-once инстанс реального подкласса на
            // main-потоке (он же путь STEP-worker'а), переиспользуемый между
            // вызовами:
            //   EPIBTX-цепочка (EPIBTX/EPIBTX_LNS/PEPIBTX/PEPIBTX_LNS) →
            //     persistent reuse + op_inherit warm-start ВНУТРИ get_impl;
            //   EPIBT/EPIBT_LNS/PEPIBT_LNS/MSEPIBTX*/PMSEPIBTX* → свежий солвер
            //     каждый get_impl (byte-identical прежнему свежему конструированию).
            // Типы вне фабрики (TFOG_EPIBT/TFOG_EPIBTX) → FAILED_ASSERT внутри
            // make_planner (тот же ASSERT-эффект, что раньше давал get_planner).
            // micro/tick-inheritance (EPIBTX_MICRO/PEPIBTX_MICRO_LNS/TICK_DIJKSTRA)
            // обработаны явными case'ами выше — у них своя per-tick логика
            // (g_micro_prev_* / set_sim_tick), не выражаемая фабрикой. Статик
            // переживает вызовы (single-thread main): planner.type фиксирован за
            // прогон, смена pt пересобирает инстанс.
            static std::unique_ptr<bridge::Planner> micro_planner;
            static straple::PlannerType micro_planner_type = straple::PlannerType::NUM;
            if (micro_planner == nullptr || micro_planner_type != pt) {
                micro_planner = bridge::make_planner(pt);
                micro_planner_type = pt;
            }
            // Follow-the-flow: публикуем позиции/цели агентов в фоновый сервис и
            // (при tflow_dump) снимаем кадр guide-путей. Тот же helper, что в
            // STEP-worker'е → follow работает и в SYNC_STEP/TICK/DEFAULT (EPIBTX
            // на этих картах после mode-flip). No-op при tflow_follow=false.
            straple::maybe_publish_epibtx_tflow_follow(robots, timestep);
            const bridge::Planner::Request request{
                    robots, end_time, epibt_seed,
                    static_cast<uint32_t>(bridge::compute_min_plan_steps(env)),
                    timestep};
            bridge::Planner::Result micro_result = micro_planner->get(request);
#ifdef LORR_STATS
            // SYNC_STEP/TICK путь: тот же make_planner+get, что у STEP-worker'а, но
            // синхронно в main-потоке. Снимаем те же метрики солвера (рекурсия,
            // LNS-свипы) в общий EpibtxAggregateInfo → metrics.planner.<type>.* —
            // иначе SYNC-ячейки в CSV пустые. solve_time_ms берём из фазового
            // μs-таймера solve-цикла (как в async-пути), чтобы не было ложного 0.
            {
                straple::EpibtxInfo stat;
                stat.tick = timestep;
                stat.n_agents = n;
                stat.planner_type = static_cast<int>(straple::get_config().planner.type);
                stat.is_lns = straple::planner_type_to_string(straple::get_config().planner.type).find("LNS") != std::string::npos;
                stat.recursion = static_cast<long long>(micro_result.diag_recursion_total);
                stat.max_chain_depth = static_cast<long>(micro_result.diag_max_chain_depth);
                stat.lns.sweeps = static_cast<long long>(micro_result.diag_lns_sweeps);
                stat.lns.sweeps_accepted = static_cast<long long>(micro_result.diag_lns_sweeps_accepted);
                stat.lns.recursion = static_cast<long long>(micro_result.diag_lns_recursion);
                stat.lns.solve_time_ms = micro_result.diag_lns_solve_time_ms;
                stat.build_total = static_cast<long long>(micro_result.diag_build_total);
                stat.build_accept_first_try = static_cast<long long>(micro_result.diag_build_accept_first_try);
                stat.build_accept_via_chain = static_cast<long long>(micro_result.diag_build_accept_via_chain);
                stat.build_rejected = static_cast<long long>(micro_result.diag_build_rejected);
                stat.build_timeout = static_cast<long long>(micro_result.diag_build_timeout);
                stat.op_considered = static_cast<long long>(micro_result.diag_op_considered);
                stat.op_accepted = static_cast<long long>(micro_result.diag_op_accepted);
                stat.push_chain_count = static_cast<long long>(micro_result.diag_push_chain_count);
                stat.push_chain_depth_sum = static_cast<long long>(micro_result.diag_push_chain_depth_sum);
                stat.agents_wait_final = static_cast<long long>(micro_result.diag_agents_wait_final);
                stat.agents_move_final = static_cast<long long>(micro_result.diag_agents_move_final);
                stat.agents_skipped_init = static_cast<long long>(micro_result.diag_agents_skipped_init);
                stat.solve_time_ms = static_cast<double>(micro_result.diag_phase_solve_loop_us) / 1000.0;
                stat.preprocess_time_ms = static_cast<double>(micro_result.diag_phase_preprocess_us) / 1000.0;
                stat.cleanup_time_ms = static_cast<double>(micro_result.diag_phase_cleanup_us) / 1000.0;
                stat.init_smart_dist_time_ms = static_cast<double>(micro_result.diag_phase_init_smart_dist_us) / 1000.0;
                stat.mt = micro_result.diag_mt;
                for (const auto &acts: micro_result.horizon) {
                    if (acts.empty() || acts[0] == straple::ActionType::WAIT) {
                        stat.planned_wait++;
                    } else if (acts[0] == straple::ActionType::FORWARD) {
                        stat.planned_forward++;
                    }
                }
                straple::epibtx_observe(stat);
            }
#endif
            horizon = std::move(micro_result.horizon);
            break;
        }
    }
    return horizon;
}

// MICRO_PLANNER=ENABLE process_new_plan — per-tick через side-channel:
//   - регистрирует side-channel pointer (g_simulator_staged_ptr),
//   - готовит backend (граф/HM/operations),
//   - возвращает predicted_states ≈ system_states (без forward-симуляции),
//   - НЕ вызывает run_micro_solver (это делает next_command_micro_planner),
//   - НЕ вызывает DefaultPlanner::execute_process_new_plan (TPG конфликтует
//     с per-tick перезаписями staged_actions),
//   - очищает staged_actions[i] до пустого.
std::vector<::State> process_new_plan_micro(SharedEnvironment *env,
                                            int sync_time_limit,
                                            Plan &plan_struct,
                                            std::vector<std::vector<Action>> &staged_actions) {
    namespace bridge = straple::bridge::detail;
    const int n = env != nullptr ? env->num_of_agents : 0;
    if (env == nullptr || n <= 0) {
        return env != nullptr ? env->system_states : std::vector<::State>{};
    }

    (void)sync_time_limit;
    if (static_cast<int>(staged_actions.size()) < n) {
        staged_actions.resize(static_cast<size_t>(n));
    }
    // По умолчанию очищаем staged каждый planning round — иначе carryover
    // plan становится stale (см. v6 эксперимент: -84% sparse, pErr=101).
    // Если LORR_MICRO_PLANNER_STABLE_PLAN=1 включён в next_command, там же
    // мы скипаем агентов с непустым staged — но это не должно ломать sparse.
    //
    // EXCEPTION: PlannerMode::STEP / SYNC_STEP — НЕ чистим staged. Эти режимы
    // запускают solver раз в action_cost тиков (step boundary), а
    // process_new_plan может прийти между boundaries. Если чистить здесь —
    // агенты до следующего step boundary идут на W (Simulator: staged.empty()
    // → action=W), теряя N тиков productivity. STEP/SYNC_STEP сам clear+write
    // на boundary через side-channel.
    //
    // PlannerMode::TICK — чистим (per-tick rebuild, carryover ведёт к
    // stale plan, см. v6 эксперимент).
    // PlannerMode::TICK + LORR_TICK_ADAPTIVE_COMMIT — НЕ чистим: коммитим
    // joint-план между resolve'ами (как STEP/SYNC), executor сам решает когда
    // пере-решать (см. next_command_tick_adaptive_commit).
    {
        const straple::PlannerMode mode = straple::get_config().planner.mode;
        static const bool tick_adaptive_commit = []() {
            const char *p = std::getenv("LORR_TICK_ADAPTIVE_COMMIT");
            return p != nullptr && p[0] != '\0' && p[0] != '0';
        }();
        const bool keep_committed = (mode == straple::PlannerMode::STEP) ||
                (mode == straple::PlannerMode::SYNC_STEP) ||
                (mode == straple::PlannerMode::LEAD_STEP) ||
                (mode == straple::PlannerMode::TICK && tick_adaptive_commit);
        if (!keep_committed) {
            for (int i = 0; i < n; i++) {
                staged_actions[static_cast<size_t>(i)].clear();
            }
        }
    }

    g_simulator_staged_ptr = &staged_actions;
    bridge::ensure_backend(env);
    plan_struct.actions.assign(static_cast<size_t>(n), {});

    std::vector<::State> predicted = env->system_states;
    if (static_cast<int>(predicted.size()) < n) {
        predicted.resize(static_cast<size_t>(n));
    }
    for (auto &st : predicted) {
        st.counter.count = 0;
        st.current_action = Action::NA;
        st.delay.inDelay = 0;
    }
    return predicted;
}

// MICRO_PLANNER=ENABLE per-tick side-channel.
//
// Зачем нужен side-channel:
//   - `Executor::next_command(int, vector<ExecutionCommand>&)` (inc/Executor.h —
//     unmodifiable, см. Evaluation_Environment.md) НЕ имеет параметра
//     `staged_actions&`. Доступ к Simulator::staged_actions есть только через
//     `process_new_plan(..., staged_actions&)`. Чтобы запускать solver реально
//     каждый тик в next_command (и его план попадал в Simulator::staged_actions),
//     нужен side-channel: запоминаем указатель на staged_actions в
//     process_new_plan, используем в next_command.
//   - Указатель валиден всё время жизни Simulator: внешний vector на поле
//     Simulator не перемещается; sub-vector'ы внутри (staged_actions[i]) могут
//     перевыделять память при push_back, но указатель на них (внешний vector
//     элементов) — стабилен.
//   - Sync через env: Simulator::sync_shared_env вызывается КАЖДЫЙ Move ПЕРЕД
//     next_command (CompetitionSystem.cpp:226), так что указатель есть и
//     env->staged_actions ≡ Simulator::staged_actions на момент next_command.
//   - Пишем напрямую в Simulator::staged_actions через указатель → Simulator::move
//     (Simulator.cpp:167) подхватит наш план через `staged_actions[i].front()`.
//
// Требует `--disableStagedActionValidation` (обязательно для combined-track при
// MICRO_PLANNER=ENABLE, см. solution/readme/run_remote.md:80, todo.md §8.5).
void next_command_micro_planner(Executor *exe, int exec_time_limit,
                                std::vector<ExecutionCommand> &agent_command,
                                straple::PlannerType pt) {
    namespace bridge = straple::bridge::detail;
    SharedEnvironment *env = exe != nullptr ? exe->env : nullptr;
    if (env == nullptr) {
        return;
    }
    const int n = env->num_of_agents;
    if (n <= 0) {
        return;
    }

    if (g_simulator_staged_ptr == nullptr) {
        return;
    }

    // (1) Бекенд + sync HM с малым deadline (~10% бюджета).
    bridge::ensure_backend(env);
    const TimePoint now = straple::get_now();
    const int safe_budget_ms = std::max(1, exec_time_limit);
    const int hm_ms = std::max(1, safe_budget_ms / 10);
    const int solver_ms = std::max(1, (safe_budget_ms * 8) / 10);  // 80%
    const TimePoint sync_deadline = now + std::chrono::milliseconds(hm_ms);
    const TimePoint solver_end_time = now + std::chrono::milliseconds(solver_ms);
    bridge::sync_hm_targets(env, sync_deadline);

    // (2) Подменить task data из bridge-кэша (как process_new_plan_micro).
    bool cache_was_valid = false;
    std::vector<std::vector<std::pair<int, int>>> saved_goal_locations;
    std::vector<int> saved_curr_task_schedule;
    TaskPool saved_task_pool;
    {
        std::lock_guard<std::mutex> guard(bridge::task_data_cache_mutex());
        const bridge::TaskDataCache &cache = bridge::get_task_data_cache();
        if (cache.valid) {
            cache_was_valid = true;
            saved_goal_locations = std::move(env->goal_locations);
            saved_curr_task_schedule = std::move(env->curr_task_schedule);
            saved_task_pool = std::move(env->task_pool);
            env->goal_locations = cache.goal_locations;
            env->curr_task_schedule = cache.curr_task_schedule;
            env->task_pool = cache.task_pool;
        }
    }
    if (!cache_was_valid) {
        // Самый первый тик — задач ещё нет, плана не построим. Все agent_command
        // ставим STOP, Simulator зальёт W. Безопасно для warm-up.
        for (int i = 0; i < n; i++) {
            agent_command[i] = ExecutionCommand::STOP;
        }
        return;
    }
    struct EnvTaskRestorer {
        SharedEnvironment *env;
        std::vector<std::vector<std::pair<int, int>>> goal_locations;
        std::vector<int> curr_task_schedule;
        TaskPool task_pool;
        ~EnvTaskRestorer() {
            env->goal_locations = std::move(goal_locations);
            env->curr_task_schedule = std::move(curr_task_schedule);
            env->task_pool = std::move(task_pool);
        }
    };
    EnvTaskRestorer restorer{env, std::move(saved_goal_locations),
                             std::move(saved_curr_task_schedule), std::move(saved_task_pool)};

    // Phase 3 (задача 59): до fill_robots_from_roll поднимаем стейл idx_next_loc
    // свопнутого снапшота ВВЕРХ до World.crossed_idx, чтобы planner целил свежий
    // waypoint (dropoff), а не уже пройденный pickup. Мутация на by-value снапшоте
    // (restorer вернёт env). Гейт planner.fresh_goals (default-off → helper no-op →
    // байт-в-байт). Общий helper с Phase-2 continuous_hard_commit блоком.
    if (straple::get_config().planner.fresh_goals) {
        straple::bridge::detail::apply_world_fresh_idx(*env);
    }

    // (3) Snapshot World из РЕАЛЬНОГО env-state (env->system_states), НЕ из
    // env->curr_states (= predicted из последнего process_new_plan_micro).
    // Между двумя planning round'ами (~10 simulator-тиков для simple/rand)
    // реальный агент сдвигается, а env->curr_states нет — solver получал stale
    // location и предлагал FW из старой клетки, попадая в boundary/obstacle.
    //
    // EPIBTX-семейство (single-step) корректно учитывает in-progress primitives
    // через init_seed_desires/primitive_lock — passing counter/current_action
    // нужно. MSEPIBTX-family (multi-step) ассертит на double reservation если
    // видит mid-F seed → ему нужно clean state (как делает bridge::plan_paths_impl
    // через env->curr_states, которые process_new_plan_micro обнуляет).
    const bool clean_state = bridge::planner_is_msepibtx_family(pt);

    std::vector<::State> roll(static_cast<size_t>(n));
    for (int i = 0; i < n; i++) {
        const size_t ui = static_cast<size_t>(i);
        if (ui < env->system_states.size()) {
            roll[ui] = env->system_states[ui];
        } else {
            roll[ui] = bridge::planning_state(env, i);
        }
        if (clean_state) {
            roll[ui].counter.count = 0;
            roll[ui].current_action = Action::NA;
            roll[ui].delay.inDelay = 0;
        }
        bridge::clamp_agent_on_grid(env, roll[ui], "next_command_micro_planner", i);
    }
    straple::World robots(static_cast<uint32_t>(n));
    bridge::fill_robots_from_roll(env, robots, roll);
    bridge::assert_epibt_robots_graph_ok(robots);

    // (4) Solver. Per-tick бюджет ~70% от exec_time_limit (типично ~70ms).
    // На dense сценариях (1500+ агентов) 70ms может быть недостаточно для
    // координированного horizon; solver вернёт partial result, и
    // ActionModel выдаст pErr на коллизиях. В таком случае safer оставить
    // staged пустым (= W везде, агенты ждут планировщик из process_new_plan).
    std::vector<std::vector<straple::ActionType>> horizon;
    bool solver_ok = false;
    const TimePoint solver_started = straple::get_now();
    try {
        horizon = run_micro_solver(env, robots, roll, solver_end_time, pt);
        solver_ok = (static_cast<int>(horizon.size()) == n);
#ifdef LORR_STATS
        if (solver_ok) {
            // Дамп плана планера для scripts/viewer.html, БЕЗУСЛОВНЫЙ — планер всегда
            // дампит свой план (под LORR_STATS → submission не компилит). get_action_horizon()
            // срезает операцию до эффективной глубины (хвостовые W убраны), поэтому
            // допаддим хвостовыми W до полной глубины depth — операция фиксированной
            // длины, как хранится в get_operations() (EPIBTX(3) → длина 3, напр. "Fww").
            const int plan_tick = roll.empty() ? 0 : roll[0].timestep;
            const uint32_t op_depth = straple::get_config().planner.epibt.depth;
            std::vector<std::vector<straple::ActionType>> padded = horizon;
            for (auto &op : padded) {
                while (op.size() < op_depth) {
                    op.push_back(straple::ActionType::WAIT);
                }
            }
            straple::get_plan_op_log().record(plan_tick, padded);
        }
#endif // LORR_STATS
    } catch (...) {
        solver_ok = false;
    }
    // Если solver вышел за бюджет с большим запасом (>200% от выделенного),
    // считаем что план потенциально partial / inconsistent, безопаснее не
    // переписывать staged.
    const TimePoint solver_finished = straple::get_now();
    if (solver_finished > solver_end_time + std::chrono::milliseconds(solver_ms)) {
        solver_ok = false;
    }

    // Detailed per-tick stats (LORR_MICRO_SOLVER_STATS=1):
    // - solver wall time, budget hit ratio
    // - # in-progress agents (cur != WAIT)
    // - # agents with empty horizon (= "" or all WAIT)
    // - # agents with non-trivial horizon (хотя бы один F/R/C)
    // - avg horizon length
    static const bool solver_stats_enabled = []() {
        const char *p = std::getenv("LORR_MICRO_SOLVER_STATS");
        return p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0');
    }();
    if (solver_stats_enabled) {
        const long solver_ms_actual =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                        solver_finished - solver_started).count();
        int in_progress = 0;
        int empty_horizon = 0;
        int non_trivial = 0;
        int total_actions = 0;
        for (int i = 0; i < n; i++) {
            if (roll[static_cast<size_t>(i)].current_action != Action::NA &&
                    roll[static_cast<size_t>(i)].current_action != Action::W) {
                in_progress++;
            }
            if (!solver_ok || static_cast<size_t>(i) >= horizon.size()) {
                empty_horizon++;
                continue;
            }
            const auto &h = horizon[static_cast<size_t>(i)];
            bool has_active = false;
            for (auto a : h) {
                total_actions++;
                if (a != straple::ActionType::WAIT) {
                    has_active = true;
                }
            }
            if (h.empty()) {
                empty_horizon++;
            } else if (has_active) {
                non_trivial++;
            }
        }
        LOG(EXEC, DEBUG,
            "[micro_solver] t=", env->system_timestep, " n=", n,
            " ok=", solver_ok ? 1 : 0, " wall_ms=", solver_ms_actual,
            " budget_ms=", solver_ms, " in_progress=", in_progress,
            " empty_horizon=", empty_horizon, " non_trivial=", non_trivial,
            " avg_horizon_len=", n > 0 ? (double)total_actions / n : 0.0);
    }

    // (5) Pre-validation horizon (per-agent forward simulation): отлавливаем
    // невалидные FW (выход за грид / в obstacle), заменяем на W. Inter-agent
    // коллизии решаются ниже отдельным шагом (continuous-time-aware).
    //
    // (5) Pre-validation удалена. EPIBTX через operations_map / graph
    // строит paths только через валидные edges (нет F в стену / OOB),
    // а continuous-time inter-agent коллизии обрабатываются самим EPIBTX
    // в init_seed_desires (skip-on-conflict для in-progress F + non-conflict
    // seed для free agents). Executor отдает horizon as-is в staged.
    // agent_command всегда GO — planner сам решает, что valid.

    // (6) Перезаписать Simulator::staged_actions через side-channel.
    //
    // v6 эвристика "stable plan": перезаписываем staged ТОЛЬКО для агентов,
    // у которых текущий план исчерпан (sim_staged[i].empty()). Если у агента
    // ещё есть действия от предыдущего horizon'а (depth > 1 → 2+ тиков
    // плана) — используем их без перезаписи. Это устраняет осцилляцию плана
    // на близких к цели агентах: на длинных runs sim=2000 sparse v3 без
    // этой эвристики регрессировал -24.8% потому что каждый тик solver
    // выдавал чуть-чуть другие desired'ы → агент "дёргался" между ними и
    // не достигал цели.
    //
    // v6 фактически = per-tick refresh для агентов которым нужен новый
    // план + per-horizon-depth (~depth тиков) для остальных. Это компромисс
    // между "per-tick" (свежесть) и "per-planning-round" (стабильность).
    //
    // Управление: LORR_MICRO_PLANNER_STABLE_PLAN=1 — пытаться carryover.
    // **DEFAULT 0**: smoke v6 sparse sim=2000 показал катастрофу -84%
    // (carryover plan быстро становится stale → ActionModel pErr=101 на
    // 100 агентах). Stable_plan концептуально интересен но требует
    // дополнительной логики (например, ре-валидация carryover-actions
    // против текущего env state). v3 поведение (re-plan каждый тик) —
    // плохо но без catastrophe.
    //
    // NB: validation prefix-check в Simulator.cpp:110 НЕ должен пройти при
    // полной перезаписи, поэтому --disableStagedActionValidation обязателен.
    // Stable plan: carryover staged actions для agents у которых ещё есть
    // actions от прошлого horizon'а. Default OFF — carryover ведёт к stale
    // plans (env обновлен, plan для old state становится несовместим с
    // new reservations), что вызывает ActionModel reject. Per-tick re-plan
    // работает лучше.
    static const bool stable_plan_enabled = []() {
        const char *p = std::getenv("LORR_MICRO_PLANNER_STABLE_PLAN");
        if (p == nullptr || p[0] == '\0') {
            return false;
        }
        return p[0] != '0' || p[1] != '\0';
    }();
    auto &sim_staged = *g_simulator_staged_ptr;
    if (static_cast<int>(sim_staged.size()) < n) {
        sim_staged.resize(static_cast<size_t>(n));
    }
    // === Trace setup (LORR_MICRO_TRACE_AGGR): capture previous staged для diff.
    static FILE *micro_trace_fp = []() -> FILE * {
        const char *p = std::getenv("LORR_MICRO_TRACE_AGGR");
        if (p == nullptr || p[0] == '\0' || p[0] == '0') return nullptr;
        std::string path = std::string("logs/micro_trace.") + std::to_string(::getpid()) + ".ndjson";
        FILE *f = std::fopen(path.c_str(), "w");
        if (f != nullptr) {
            std::fprintf(f, "{\"ev\":\"meta\",\"pid\":%d}\n", ::getpid());
        }
        return f;
    }();
    std::vector<Action> prev_first;
    if (micro_trace_fp != nullptr) {
        prev_first.resize(static_cast<size_t>(n), Action::NA);
        for (int i = 0; i < n; i++) {
            const size_t ui = static_cast<size_t>(i);
            if (ui < sim_staged.size() && !sim_staged[ui].empty()) {
                prev_first[ui] = sim_staged[ui].front();
            }
        }
    }
    for (int i = 0; i < n; i++) {
        const size_t ui = static_cast<size_t>(i);
        if (stable_plan_enabled && !sim_staged[ui].empty()) {
            // У агента ещё есть actions от предыдущего horizon'а — не
            // трогаем, иначе get осцилляцию плана.
            continue;
        }
        sim_staged[ui].clear();
        if (solver_ok && ui < horizon.size()) {
            for (const auto a : horizon[ui]) {
                sim_staged[ui].push_back(bridge::straple_action_type_to_lorr(a));
            }
        }
    }

    // === Trace: per-tick aggregate. Дешёвый — несколько счётчиков + один
    // predict_resolve вызов. Пишет 1 строку на тик в logs/micro_trace.PID.ndjson.
    if (micro_trace_fp != nullptr) {
        int n_free = 0, n_midF = 0, n_midR = 0, n_midC = 0, n_inDelay = 0;
        int hor_F = 0, hor_R = 0, hor_C = 0, hor_W = 0, hor_NA = 0;
        int prev_F = 0, prev_W = 0, prev_NA = 0;
        int changed_first = 0;  // staged.front() изменился (new != prev и оба не NA)
        int F_to_W = 0;         // prev=F, new=W (планер «передумал»)
        int W_to_F = 0;         // prev=W, new=F
        std::vector<Action> intended(static_cast<size_t>(n), Action::W);
        for (int i = 0; i < n; i++) {
            const size_t ui = static_cast<size_t>(i);
            if (ui < env->system_states.size()) {
                const auto &st = env->system_states[ui];
                if (st.delay.inDelay) n_inDelay++;
                if (st.counter.count == 0) n_free++;
                else if (st.counter.count < st.counter.maxCount) {
                    if (st.current_action == Action::FW) n_midF++;
                    else if (st.current_action == Action::CR) n_midR++;
                    else if (st.current_action == Action::CCR) n_midC++;
                }
            }
            Action newF = (ui < sim_staged.size() && !sim_staged[ui].empty())
                    ? sim_staged[ui].front() : Action::NA;
            switch (newF) {
                case Action::FW: hor_F++; break;
                case Action::CR: hor_R++; break;
                case Action::CCR: hor_C++; break;
                case Action::W:  hor_W++; break;
                default:         hor_NA++; break;
            }
            Action prevF = prev_first[ui];
            switch (prevF) {
                case Action::FW: prev_F++; break;
                case Action::W:  prev_W++; break;
                default:         prev_NA++; break;
            }
            if (prevF != Action::NA && newF != Action::NA && prevF != newF) {
                changed_first++;
                if (prevF == Action::FW && newF == Action::W) F_to_W++;
                if (prevF == Action::W && newF == Action::FW) W_to_F++;
            }
            // intended для predict_resolve: что Simulator реально попытается выполнить
            intended[ui] = newF;
            if (ui < env->system_states.size() && env->system_states[ui].delay.inDelay) {
                intended[ui] = Action::W;
            }
            if (intended[ui] == Action::NA) intended[ui] = Action::W;
        }
        std::vector<char> chose;
        straple::priority_tpg_executor::predict_resolve_external(
                env, env->system_states, intended, chose);
        int will_F = 0, will_F_rejected = 0;
        for (int i = 0; i < n; i++) {
            if (intended[i] == Action::FW) {
                will_F++;
                if (!chose.empty() && !chose[i]) will_F_rejected++;
            }
        }
        const auto t_solver_end = std::chrono::steady_clock::now();
        const long solver_wall_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                t_solver_end - solver_started).count();
        std::fprintf(micro_trace_fp,
                "{\"ev\":\"tick\",\"t\":%d,\"n\":%d,\"solver_ms\":%ld,\"solver_ok\":%d,"
                "\"free\":%d,\"midF\":%d,\"midR\":%d,\"midC\":%d,\"inDelay\":%d,"
                "\"hor_F\":%d,\"hor_R\":%d,\"hor_C\":%d,\"hor_W\":%d,\"hor_NA\":%d,"
                "\"prev_F\":%d,\"prev_W\":%d,\"prev_NA\":%d,"
                "\"changed_first\":%d,\"F_to_W\":%d,\"W_to_F\":%d,"
                "\"will_F\":%d,\"will_F_rejected\":%d}\n",
                env->system_timestep, n, solver_wall_ms, solver_ok ? 1 : 0,
                n_free, n_midF, n_midR, n_midC, n_inDelay,
                hor_F, hor_R, hor_C, hor_W, hor_NA,
                prev_F, prev_W, prev_NA,
                changed_first, F_to_W, W_to_F,
                will_F, will_F_rejected);
        std::fflush(micro_trace_fp);
    }

    // (6.5) TICK-finalizer: post-solve sweep-collision write-through.
    //
    // Включается через LORR_TICK_FINALIZE=1 (default OFF, экспериментально).
    //
    // Зачем: на TICK с EPIBTX(3) на dense (rand-A 1500 агентов) ~11%
    // intent-F-when-free отвергаются ActionModel'ем (sweep-collision /
    // chain dependency). EPIBTX-модель `used_pos[pos][depth]` не ловит
    // эти конфликты (depth ≠ tick). См. trace на rand-A в session
    // 2026-05-15.
    //
    // Что делает: симулирует ActionModel resolution через predict_resolve
    // (mirror того же алгоритма, что и в Simulator/ActionModel) — для каждого
    // агента считает, прошёл бы его intended action или был бы отвергнут.
    // Для отвергнутых агентов **переписывает sim_staged.front() = W**.
    //
    // Почему write-through, а не только agent_command=STOP:
    //   - agent_command=STOP заставляет Simulator поставить W на этом тике,
    //     но `sim_staged.front()` остаётся `F`. На след. тике consume rule
    //     (`staged.front()==W && action==W → erase`) НЕ срабатывает (front=F),
    //     staged НЕ продвигается. Solver запускается на free agent → снова
    //     решает F → finalizer снова reject. Бесконечный цикл, агент стоит.
    //   - Старый `LORR_MICRO_PLANNER_FINALIZE=1` (в Executor::next_command после
    //     guard'а) делал именно так и показал mixed результаты: rand-C +16%,
    //     maze-B -60%, simple-6 -22% (paravozik break на узких коридорах).
    //   - Новый write-through подменяет staged.front()=W → Simulator выполняет W
    //     → consume rule очищает W из staged → на след. тике staged пуст
    //     (или horizon[1]). solver запускается заново и предложит свежий plan,
    //     не зацикливается на reject'нутом F.
    //
    // Ограничения:
    //   - Не трогаем mid-primitive агентов (counter > 0): primitive forced,
    //     replace на W нельзя.
    //   - Cascade'ит — если A reject'нут → его cell освобождается → B мог бы
    //     пройти, но мы делаем один pass. На следующем тике solver учтёт.
    static const bool tick_finalize_enabled = []() {
        const char *p = std::getenv("LORR_TICK_FINALIZE");
        if (p == nullptr || p[0] == '\0') return false;
        return p[0] != '0' || p[1] != '\0';
    }();
    if (tick_finalize_enabled && solver_ok) {
        std::vector<Action> intended(n, Action::W);
        for (int i = 0; i < n; i++) {
            const size_t ui = static_cast<size_t>(i);
            if (ui < env->system_states.size() && env->system_states[ui].delay.inDelay) {
                // Simulator затирает на W при delay; finalizer должен
                // сравнивать с тем что реально выполнится.
                intended[i] = Action::W;
                continue;
            }
            if (ui < sim_staged.size() && !sim_staged[ui].empty()) {
                intended[i] = sim_staged[ui].front();
            }
        }
        std::vector<char> chose_requested;
        straple::priority_tpg_executor::predict_resolve_external(
                env, env->system_states, intended, chose_requested);

        int blocked_F = 0;
        for (int i = 0; i < n; i++) {
            const size_t ui = static_cast<size_t>(i);
            if (intended[i] != Action::FW) {
                continue;
            }
            // mid-F primitive forced — не имеем права замещать.
            if (ui < env->system_states.size()) {
                const auto &st = env->system_states[ui];
                if (st.counter.count > 0 && st.counter.count < st.counter.maxCount &&
                        st.current_action == Action::FW) {
                    continue;
                }
            }
            if (!chose_requested.empty() && !chose_requested[i] &&
                    ui < sim_staged.size() && !sim_staged[ui].empty()) {
                sim_staged[ui].front() = Action::W;
                blocked_F++;
            }
        }
        static const bool tick_finalize_stats = std::getenv("LORR_TICK_FINALIZE_STATS") != nullptr;
        if (tick_finalize_stats && blocked_F > 0) {
            LOG(EXEC, DEBUG, "[tick_finalize] t=", env->system_timestep,
                " blocked_F=", blocked_F);
        }
    }

    // (7) Все agent_command = GO. Это значит Simulator::move возьмёт
    // staged_actions[i].front() и попытается выполнить. ActionModel сам
    // отвергнет физически невозможные actions (counter не сбросится).
    // Если staged пустой → Simulator::move сам поставит W (Simulator.cpp:163).
    for (int i = 0; i < n; i++) {
        agent_command[i] = ExecutionCommand::GO;
    }

    // (8) Опциональный per-tick диагностический trace. Активируется env
    // LORR_MICRO_TRACE=path. JSONL: одна строка на (tick, agent) +
    // одна summary-строка на тик. Цель — увидеть что solver выдал, что
    // отдали в Simulator, и сравнить с logs из ActionModel reject.
    static FILE *const trace_fp = []() -> FILE * {
        const char *p = std::getenv("LORR_MICRO_TRACE");
        if (p == nullptr || p[0] == '\0') {
            return nullptr;
        }
        return std::fopen(p, "w");
    }();
    if (trace_fp != nullptr) {
        const int tick = env->system_timestep;
        auto action_to_char = [](Action a) -> char {
            switch (a) {
                case Action::FW: return 'F';
                case Action::CR: return 'R';
                case Action::CCR: return 'C';
                case Action::W: return 'W';
                default: return 'N';
            }
        };
        auto atype_to_char = [](straple::ActionType a) -> char {
            switch (a) {
                case straple::ActionType::FORWARD: return 'F';
                case straple::ActionType::ROTATE: return 'R';
                case straple::ActionType::COUNTER_ROTATE: return 'C';
                case straple::ActionType::WAIT: return 'W';
                default: return '?';
            }
        };
        for (int i = 0; i < n; i++) {
            const size_t ui = static_cast<size_t>(i);
            const ::State &sys = (ui < env->system_states.size())
                    ? env->system_states[ui]
                    : ::State{};
            int target_cell = -1;
            int task_id = -1;
            if (ui < env->curr_task_schedule.size()) {
                task_id = env->curr_task_schedule[ui];
            }
            if (task_id >= 0) {
                auto it = env->task_pool.find(task_id);
                if (it != env->task_pool.end()) {
                    const Task &t = it->second;
                    if (t.idx_next_loc >= 0 &&
                            static_cast<size_t>(t.idx_next_loc) < t.locations.size()) {
                        target_cell = t.locations[static_cast<size_t>(t.idx_next_loc)];
                    }
                }
            }
            std::string horizon_str;
            if (solver_ok && ui < horizon.size()) {
                for (const auto a : horizon[ui]) {
                    horizon_str += atype_to_char(a);
                }
            } else {
                horizon_str = "(no_solver)";
            }
            std::string staged_str;
            if (ui < sim_staged.size()) {
                for (const auto a : sim_staged[ui]) {
                    staged_str += action_to_char(a);
                }
            }
            std::fprintf(trace_fp,
                    "{\"t\":%d,\"a\":%d,\"loc\":%d,\"ori\":%d,\"cnt\":%d/%d,\"cur\":%d,"
                    "\"task\":%d,\"target\":%d,\"horizon\":\"%s\",\"staged\":\"%s\","
                    "\"solver_ok\":%d}\n",
                    tick, i, sys.location, sys.orientation,
                    sys.counter.count, sys.counter.maxCount,
                    static_cast<int>(sys.current_action),
                    task_id, target_cell, horizon_str.c_str(), staged_str.c_str(),
                    solver_ok ? 1 : 0);
        }
        std::fflush(trace_fp);
    }

    // (9) Буферизованный per-agent JSON-trace (LORR_MICRO_AGENT_TRACE=1).
    // В отличие от (8) LORR_MICRO_TRACE — НИКАКОГО I/O в горячем цикле: первые
    // trace_ticks тиков копим срез в память (O(K)/тик), по закрытии окна один
    // detached-поток сериализует всё в ОДИН json. Цель — увидеть real_pos /
    // planner_first / horizon, не отъедая solver-бюджет на крупных картах
    // (executed action восстанавливается из дельты loc/ori соседних тиков).
    // Default OFF; для TICK срез на каждый тик, для SYNC_STEP — на каждый
    // step boundary (micro_planner зовётся только там). trace_ticks ≪ steps.
    {
        static const bool agent_trace_on = []() {
            const char *p = std::getenv("LORR_MICRO_AGENT_TRACE");
            return p != nullptr && p[0] != '\0' && p[0] != '0';
        }();
        if (agent_trace_on) {
            static const int trace_ticks = []() {
                const char *p = std::getenv("LORR_MICRO_AGENT_TRACE_TICKS");
                return (p != nullptr && p[0] != '\0') ? std::max(1, std::atoi(p)) : 300;
            }();
            static const int trace_agents_cap = []() {
                const char *p = std::getenv("LORR_MICRO_AGENT_TRACE_AGENTS");
                return (p != nullptr && p[0] != '\0') ? std::max(1, std::atoi(p)) : 64;
            }();
            struct AgentSlice {
                int i, loc, ori, cnt, maxc, cur, delay, task, target;
                std::string first, horizon, staged;
            };
            struct TickSlice {
                int t;
                std::vector<AgentSlice> agents;
            };
            static std::vector<TickSlice> buffer;
            static bool flushed = false;
            const int tick = env->system_timestep;
            if (!flushed && tick < trace_ticks) {
                auto atype_char = [](straple::ActionType a) -> char {
                    switch (a) {
                        case straple::ActionType::FORWARD: return 'F';
                        case straple::ActionType::ROTATE: return 'R';
                        case straple::ActionType::COUNTER_ROTATE: return 'C';
                        case straple::ActionType::WAIT: return 'W';
                        default: return '?';
                    }
                };
                auto act_char = [](Action a) -> char {
                    switch (a) {
                        case Action::FW: return 'F';
                        case Action::CR: return 'R';
                        case Action::CCR: return 'C';
                        case Action::W: return 'W';
                        default: return 'N';
                    }
                };
                const int k = std::min(n, trace_agents_cap);
                TickSlice ts;
                ts.t = tick;
                ts.agents.reserve(static_cast<size_t>(k));
                for (int i = 0; i < k; i++) {
                    const size_t ui = static_cast<size_t>(i);
                    AgentSlice s{};
                    s.i = i;
                    const ::State &sys = (ui < env->system_states.size())
                            ? env->system_states[ui]
                            : ::State{};
                    s.loc = sys.location;
                    s.ori = sys.orientation;
                    s.cnt = sys.counter.count;
                    s.maxc = sys.counter.maxCount;
                    s.cur = static_cast<int>(sys.current_action);
                    s.delay = sys.delay.inDelay ? 1 : 0;
                    s.task = (ui < env->curr_task_schedule.size())
                            ? env->curr_task_schedule[ui] : -1;
                    s.target = -1;
                    if (s.task >= 0) {
                        auto it = env->task_pool.find(s.task);
                        if (it != env->task_pool.end()) {
                            const Task &t = it->second;
                            if (t.idx_next_loc >= 0 &&
                                    static_cast<size_t>(t.idx_next_loc) < t.locations.size()) {
                                s.target = t.locations[static_cast<size_t>(t.idx_next_loc)];
                            }
                        }
                    }
                    if (solver_ok && ui < horizon.size()) {
                        for (const auto a : horizon[ui]) {
                            s.horizon += atype_char(a);
                        }
                    }
                    s.first = s.horizon.empty() ? std::string("-")
                            : std::string(1, s.horizon[0]);
                    if (ui < sim_staged.size()) {
                        for (const auto a : sim_staged[ui]) {
                            s.staged += act_char(a);
                        }
                    }
                    ts.agents.push_back(std::move(s));
                }
                buffer.push_back(std::move(ts));
            }
            if (!flushed && tick >= trace_ticks - 1) {
                flushed = true;
                std::string mapbase = env->map_name;
                {
                    const auto slash = mapbase.find_last_of('/');
                    if (slash != std::string::npos) {
                        mapbase = mapbase.substr(slash + 1);
                    }
                    const auto dot = mapbase.find(".map");
                    if (dot != std::string::npos) {
                        mapbase = mapbase.substr(0, dot);
                    }
                }
                const std::string mode =
                        straple::planner_mode_to_string(straple::get_config().planner.mode);
                const int action_cost = std::max(1, env->max_counter);
                const int pid = static_cast<int>(::getpid());
                const std::string path = "logs/micro_agent_trace." + mapbase + "." + mode +
                        "." + std::to_string(n) + "ag." + std::to_string(pid) + ".json";
                std::thread([buf = std::move(buffer), path, mapbase, mode,
                             action_cost, agents_total = n, ticks_cap = trace_ticks]() {
                    FILE *f = std::fopen(path.c_str(), "w");
                    if (f == nullptr) {
                        return;
                    }
                    std::string out;
                    out.reserve(static_cast<size_t>(1) << 20);
                    out += "{\"meta\":{\"map\":\"" + mapbase + "\",\"mode\":\"" + mode +
                           "\",\"n\":" + std::to_string(agents_total) +
                           ",\"action_cost\":" + std::to_string(action_cost) +
                           ",\"trace_ticks\":" + std::to_string(ticks_cap) +
                           "},\"ticks\":[";
                    bool first_tick = true;
                    for (const auto &ts : buf) {
                        if (!first_tick) {
                            out += ",";
                        }
                        first_tick = false;
                        out += "{\"t\":" + std::to_string(ts.t) + ",\"agents\":[";
                        bool first_agent = true;
                        for (const auto &s : ts.agents) {
                            if (!first_agent) {
                                out += ",";
                            }
                            first_agent = false;
                            out += "{\"i\":" + std::to_string(s.i) +
                                   ",\"loc\":" + std::to_string(s.loc) +
                                   ",\"ori\":" + std::to_string(s.ori) +
                                   ",\"cnt\":" + std::to_string(s.cnt) +
                                   ",\"max\":" + std::to_string(s.maxc) +
                                   ",\"cur\":" + std::to_string(s.cur) +
                                   ",\"delay\":" + std::to_string(s.delay) +
                                   ",\"task\":" + std::to_string(s.task) +
                                   ",\"target\":" + std::to_string(s.target) +
                                   ",\"first\":\"" + s.first + "\"" +
                                   ",\"hor\":\"" + s.horizon + "\"" +
                                   ",\"staged\":\"" + s.staged + "\"}";
                        }
                        out += "]}";
                    }
                    out += "]}\n";
                    std::fwrite(out.data(), 1, out.size(), f);
                    std::fclose(f);
                }).detach();
            }
        }
    }
}

// =====================================================================
// STEP_PLANNER trace: события (per step boundary) копятся в Simulator
// через side-channel `env->step_planner_events_sink`, и в финальный
// out.json уходят как поле `stepPlanner`. См. inc/Simulator.h /
// src/Simulator.cpp / src/CompetitionSystem.cpp.
//
// Per step boundary одна json-запись:
//   {
//     "tick": T, "action_cost": A, "n": N, "solver_wall_ms": M,
//     "pred_mismatch_loc": X, "pred_mismatch_ori": Y,
//     "agents_with_staged": K1, "agents_empty_staged": K2,
//     "avg_staged_size": S,
//     "horizons": "F.../W..." per-agent,  // optional, см. ниже
//   }
// =====================================================================

int predict_next_loc_helper(int loc, int ori, int cols, straple::ActionType a) {
    if (a != straple::ActionType::FORWARD) return loc;
    // ori: 0=East (+1), 1=South (+cols), 2=West (-1), 3=North (-cols)
    switch (ori) {
        case 0: return loc + 1;
        case 1: return loc + cols;
        case 2: return loc - 1;
        case 3: return loc - cols;
    }
    return loc;
}

int predict_next_ori_helper(int ori, straple::ActionType a) {
    if (a == straple::ActionType::ROTATE) return (ori + 1) % 4;
    if (a == straple::ActionType::COUNTER_ROTATE) return (ori + 3) % 4;
    return ori;
}

// =====================================================================
// AsyncStepPlanner singleton + helpers.
//
// Главный поток:
//   (1) На step boundary в next_command_step_planner: arm planner-дедлайна
//       (tick_start + move_tl − margin − transfer) + harvest готового horizon
//       → staged_actions через side-channel. На cold start (первый boundary)
//       async ещё ничего не считал → fallback на синхронный solve через
//       next_command_micro_planner.
//   (2) На launch-тике (следующий после boundary при coop; сам boundary при
//       легаси/LEAD-геометрии) после backend + head_conflict_guard:
//       launch_async_step_solve_after_guard собирает predicted state агентов
//       «к моменту следующего step boundary» и стартует новый async-job;
//       остановит его armed planner-дедлайн следующего harvest'а.
// =====================================================================

[[nodiscard]] straple::AsyncStepPlanner &async_step_planner_singleton() {
    static straple::AsyncStepPlanner instance;
    return instance;
}

namespace {

// Cold-start guard: на первом step boundary worker ещё не получал job → нет
// готового horizon. Делаем один синхронный solve, дальше пайплайн чисто async.
bool g_step_async_warm = false;
int g_step_async_last_boundary_ts = -1;

// Ближайший boundary, для которого async-job уже запущен (оконный catch-up launch,
// planning-55). Точечный гейт «launch ровно на тике boundary−X» терял запуск, когда
// этот тик проглатывался Simulator::move_all_wait (overrun sync-solve > move_tl
// съедает тики БЕЗ вызова executor'а): worker простаивал период, а при X=period−1
// пропуск замыкался навечно (fallback-solve каждого следующего boundary снова съедал
// launch-тик t≡1 — коллапс bos/fulfill-B/orz X=2, dead_frac=1/period, worker не
// запущен ни разу за прогон). -1 = ещё не запускались.
long long g_step_launch_done_boundary = -1;

// Начало move_tl-окна ТЕКУЩЕГО тика: снимается в Executor::next_command до
// backend-диспатча. Boundary-harvest считает от него cooperative-дедлайн планера
// (tick_start + move_tl − margin − transfer) — pre-harvest оверхед (continuous-
// scheduler publish, predict-метрики) честно вычитается из окна, а не сдвигает его.
straple::TimePoint g_step_tick_start{};

// =====================================================================
// LORR_STEP_TRACE NDJSON logger.
// =====================================================================
//
// Активируется LORR_STEP_TRACE=path. Пишет per-boundary события:
// timings, predict accuracy, kоличество rejects.
// LORR_STEP_TRACE_AGENTS=1 — добавить per-agent предикт-vs-actual diff.
//
// Цель: ответить на вопросы (1) насколько точен predict; (2) сколько
// время реально работает worker; (3) где между launch и use horizon
// картинка разъезжается.
[[nodiscard]] FILE *step_trace_file() {
    static FILE *fp = []() -> FILE * {
        const char *p = std::getenv("LORR_STEP_TRACE");
        if (p == nullptr || p[0] == '\0') return nullptr;
        // ВАЖНО: значение env должно быть БЕЗ слэшей — оно попадает в tag
        // имени run_<tag>.log в benchmark.py (_env_extra_tag), а слэш в имени
        // файла → No such file or directory. Поэтому всегда кладём в logs/
        // с суффиксом PID (parallel bench процессы → разные файлы).
        std::string name(p);
        // Удалим возможные `/` в значении на всякий случай.
        for (auto &c : name) if (c == '/') c = '_';
        std::string path = std::string("logs/") + name + "." + std::to_string(::getpid()) + ".ndjson";
        FILE *f = std::fopen(path.c_str(), "w");
        if (f != nullptr) {
            std::fprintf(f, "{\"ev\":\"meta\",\"format\":\"step_planner_v1\",\"pid\":%d,\"path\":\"%s\"}\n",
                    ::getpid(), path.c_str());
        }
        return f;
    }();
    return fp;
}

[[nodiscard]] bool step_trace_per_agent() {
    static bool v = []() {
        const char *p = std::getenv("LORR_STEP_TRACE_AGENTS");
        return p != nullptr && p[0] != '\0' && p[0] != '0';
    }();
    return v;
}

// Multi-tick mini-simulator predict — default-on для async STEP. Прогон
// action_cost тиков с predict_resolve_external oracle на каждом тике +
// правильное staged consumption + mid-primitive continuation.
//
// Bench 2026-05-18 (10000 ticks, EPIBTX, PlannerMode::STEP):
//   fulfill-A:  2801 → 9553   (+241%)
//   fulfill-B:  7255 → 17958  (+148%)
//   rand-A:     6923 → 8957   (+29%)
//   rand-D:     6818 → 8352   (+22%)
//   maze-B:     590 → 788     (+34%)
// Net: multi-tick async EPIBTX обгоняет SYNC submission (LNS_MT v6) на
// 6/8 maze-A/B+room-A/B+rand-A/B/C/D maps (rand-A, rand-C, rand-D, maze-B, room-A, room-B).
//
// LORR_ASYNC_STEP_SINGLETICK=1 — fallback на старый naive 1-tick predict
// (для debug / regression tests). См. step_async_force_commit.md §10.3
// Idea E.
[[nodiscard]] bool async_step_singletick_predict() {
    static bool inited = false;
    static bool enabled = false;
    if (!inited) {
        inited = true;
        const char *p = std::getenv("LORR_ASYNC_STEP_SINGLETICK");
        enabled = (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
    }
    return enabled;
}

// Snapshot предсказанных позиций после launch_async. Используется на
// следующем boundary чтобы посчитать predict-mismatch и (при включенном
// LORR_ASYNC_STEP_RESYNC) для re-validation horizon vs actual state.
struct StepPlannerPredictedAgent {
    int location = -1;
    int orientation = -1;
    int counter_count = 0;
    ::Action current_action = ::Action::NA;
};
std::vector<StepPlannerPredictedAgent> &step_async_last_predicted() {
    static std::vector<StepPlannerPredictedAgent> v;
    return v;
}

// LORR_ASYNC_STEP_RESYNC=1 — на boundary T+ac перед apply горизонта от
// worker'а сравнить actual state vs predicted (то что worker полагал).
// Для агентов с расхождением (location/orientation/mid-primitive) —
// patch horizon[i] = [] (Simulator выдаст W). Защита от applying плана,
// построенного для несуществующего state'а.
[[nodiscard]] bool async_step_resync_enabled() {
    static bool inited = false;
    static bool enabled = false;
    if (!inited) {
        inited = true;
        const char *p = std::getenv("LORR_ASYNC_STEP_RESYNC");
        enabled = (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
    }
    return enabled;
}

// LORR_EPIBTX_ZERO_PREDICT=1 (default OFF) — STEP worker планирует от РЕАЛЬНОГО
// текущего состояния агентов, БЕЗ предсказания на period тиков вперёд. Убирает
// position-divergence (predicted↔actual) в корне (а не уменьшает её периодом, как
// LORR_STEP_PERIOD). Две части (обе под этим флагом):
//   (1) launch (launch_async_step_solve_after_guard): roll строится из
//       env->system_states (реальные counter/current_action — mid-primitive
//       агенты попадают в EPIBTX как in-flight через primitive_lock, БЕЗ
//       forward-roll), а не из predict_states_after_action_cost_multitick.
//       Snapshot launch-state кладётся в step_async_last_predicted() (= S_launch).
//   (2) consume (next_command_step_planner): план готов спустя period тиков —
//       агенты успели продвинуться. Re-sync handoff: для каждого агента
//       сравниваем actual с {S_launch, post-horizon[0](S_launch)} и выдаём
//       horizon[offset..] (offset = число завершённых примитивов, 0 или 1).
//       Агент, ушедший в третью клетку (план разошёлся) → patch staged=[] (W).
// Async, main thread не блокируется (в отличие от SYNC_STEP). Default OFF →
// прежний predicted-путь, байт-в-байт флагман.
[[nodiscard]] bool zero_predict_enabled() {
    static bool inited = false;
    static bool enabled = false;
    if (!inited) {
        inited = true;
        const char *p = std::getenv("LORR_EPIBTX_ZERO_PREDICT");
        enabled = (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
    }
    return enabled;
}

// LORR_STEP_SYNC_RESOLVE_DIV=N — порог расхождения predicted↔actual (в %% от
// числа агентов). Когда на step boundary доля разошедшихся агентов > N%%,
// горизонт от worker'а (построенный на predicted state) ОТБРАСЫВАЕТСЯ и план
// пересчитывается СИНХРОННО на actual state через next_command_micro_planner
// (тот же путь, что SYNC_STEP / cold-start). Закрывает prediction-gap: на
// «грязных» boundary STEP ведёт себя как SYNC_STEP, на «чистых» — оставляет
// дешёвый async-горизонт. unset / отрицательное → выключено (byte-identical
// flagship). =0 → пересчёт при любом расхождении (>0 агентов). =100 → никогда.
[[nodiscard]] int step_sync_resolve_div_threshold() {
    static int v = []() -> int {
        const char *p = std::getenv("LORR_STEP_SYNC_RESOLVE_DIV");
        if (p == nullptr || p[0] == '\0') {
            return -1;
        }
        return std::atoi(p);
    }();
    return v;
}

// LORR_STEP_SYNC_RESOLVE_REJ=N — порог НЕВЫПОЛНИМОСТИ плана (в %% от агентов).
// В отличие от _DIV (расхождение позиций), этот гейт меряет, у скольких
// свободных агентов ПЕРВОЕ действие worker-горизонта ActionModel отверг бы на
// actual state (predict_resolve). Расхождение позиций на ОТКРЫТЫХ картах (dense)
// часто безвредно — план остаётся выполнимым; на УЗКИХ (tunnel) одна ошибка
// предсказания делает план невыполнимым (reject каскадом). Reject-доля разводит
// эти случаи map-agnostic скаляром: высокий reject → план плохой → sync-пересчёт;
// низкий reject → план выполним (бюджетно-уточнён passes) → оставляем worker'а.
// unset / отрицательное → выключено (byte-identical). =0 → пересчёт при любом
// reject (>0). Независим от _DIV (срабатывает любой из двух гейтов).
[[nodiscard]] int step_sync_resolve_rej_threshold() {
    static int v = []() -> int {
        const char *p = std::getenv("LORR_STEP_SYNC_RESOLVE_REJ");
        if (p == nullptr || p[0] == '\0') {
            return -1;
        }
        return std::atoi(p);
    }();
    return v;
}

// LORR_STEP_SYNC_SMALLMAP_CELLS=X — порог РАЗМЕРА карты (free_cells). На КРОШЕЧНЫХ
// картах (free_cells < X) prediction структурно вредит, а budget worker'а не нужен
// (мало координации) → агрессивный sync-пересчёт при ЛЮБОМ расхождении (как _DIV=0).
// На БОЛЬШИХ картах (dense, free_cells >> X) гейт молчит → reject-gate сохраняет
// budget-план. free_cells = число свободных клеток (физический скаляр карты, не имя):
// simple.map=9, tunnel.map=28, maze=666, dense≫ — порог ~100-200 чисто разделяет.
// unset/отрицательное → выключено.
[[nodiscard]] int step_sync_smallmap_threshold() {
    static int v = []() -> int {
        const char *p = std::getenv("LORR_STEP_SYNC_SMALLMAP_CELLS");
        if (p == nullptr || p[0] == '\0') {
            return -1;
        }
        return std::atoi(p);
    }();
    return v;
}

// LORR_STEP_LEAD_SYNC_FALLBACK (default OFF, planning-55) — в LEAD_STEP mid-period
// (0<X<period) при miss'е worker'а (got_async=false после warm-up) делать синхронный
// solve на ACTUAL state вместо stale staged. Был фиксом СИСТЕМАТИЧЕСКИХ miss'ов
// budget-эпохи (planning-53: один промах → пустой staged → W-флот → congestion spiral →
// метастабильный gridlock, задача 57 «X=7=0»). На deadline-модели worker обязан выйти к
// armed-дедлайну (miss — редкое единичное событие), а fallback-solve > move_tl
// ПРОГЛАТЫВАЕТ тики (Simulator::move_all_wait без вызова executor'а) — в т.ч. launch-тик
// следующего job'а → замок «worker не запускается вообще» (коллапс LEAD X=period−1:
// bos/fulfill-B/orz X=2, dead=1/period). LEAD на miss теперь едет по stale staged,
// как STEP. =1 включает легаси-фоллбек (регресс-дебаг).
[[nodiscard]] bool step_lead_sync_fallback_enabled() {
    static bool enabled = []() {
        const char *p = std::getenv("LORR_STEP_LEAD_SYNC_FALLBACK");
        return p != nullptr && p[0] == '1' && p[1] == '\0';
    }();
    return enabled;
}

// LORR_STEP_LAUNCH_CATCHUP (default ON, planning-55) — оконный launch async-job'а:
// job стартует на ПЕРВОМ живом тике окна [boundary−X, boundary) с глубиной predict =
// остаток тиков до boundary (если для этого boundary ещё не запускались). На
// непроглоченных тиках поведение байт-в-байт как у точечного гейта (launch на
// boundary−X, глубина X); отличие только при съеденных move_all_wait тиках — запуск
// не теряется. См. g_step_launch_done_boundary. =0 → легаси точечный гейт
// `(t+X) % period == 0` (регресс-дебаг).
[[nodiscard]] bool step_launch_catchup_enabled() {
    static bool enabled = []() {
        const char *p = std::getenv("LORR_STEP_LAUNCH_CATCHUP");
        return p == nullptr || p[0] == '\0' || p[0] != '0' || p[1] != '\0';
    }();
    return enabled;
}

// LORR_STEP_COOP_YIELD (default ON) — deadline-модель STEP/LEAD_STEP worker'а (planning-55).
// На step-boundary тике (когда план понадобился) executor arm'ит planner_solve_deadline() по
// РЕАЛЬНОМУ времени = tick_start + (move_tl − exec_margin − transfer). Worker-solve
// (epibt/epibtx/pepibtx семейство) проверяет planner_deadline_reached() и выходит НЕМЕДЛЕННО
// с лучшим найденным планом; executor ждёт worker до tick_start + (move_tl − exec_margin) —
// на `transfer` мс позже, чтобы забрать план + записать staged, оставаясь в move_tl-окне →
// Simulator::move не штампует dead-тики (congestion spiral). Дедлайн ставится ПО ФАКТУ в тот
// тик, где план нужен — БЕЗ budget-формул «N тиков × время»: end_time job'а — дальний
// safety-cap, единственный штатный стоп — armed deadline. Worker использует ВСЁ время до
// дедлайна (максимум LNS-качества); launch уходит с boundary-тика на следующий (predict-roll
// не конкурирует с harvest за move_tl-окно). =0 → легаси budget-модель (launch на boundary,
// worker до budget-end_time, harvest-wait до period·action_time−5; deadline disarmed).
[[nodiscard]] bool step_coop_yield_enabled() {
    static bool enabled = []() {
        const char *p = std::getenv("LORR_STEP_COOP_YIELD");
        return p == nullptr || p[0] == '\0' || p[0] != '0' || p[1] != '\0';
    }();
    return enabled;
}

// LORR_STEP_COOP_YIELD_MARGIN_MS (default 10) — запас EXECUTOR'а под конец move_tl-окна:
// executor ждёт worker до move_tl − margin (=90ms при move_tl 100) и НЕ дольше. См.
// step_coop_yield_enabled.
[[nodiscard]] int step_coop_yield_margin_ms() {
    static int v = []() {
        const char *p = std::getenv("LORR_STEP_COOP_YIELD_MARGIN_MS");
        return (p != nullptr && p[0] != '\0') ? std::max(0, std::atoi(p)) : 10;
    }();
    return v;
}

// LORR_STEP_COOP_YIELD_TRANSFER_MS (default 10) — на сколько РАНЬШЕ executor-дедлайна выходит
// PLANNER: даёт executor'у это время на poll плана + запись staged (planner-дедлайн =
// executor-дедлайн − transfer = move_tl − margin − transfer = 80ms). См. step_coop_yield_enabled.
[[nodiscard]] int step_coop_yield_transfer_ms() {
    static int v = []() {
        const char *p = std::getenv("LORR_STEP_COOP_YIELD_TRANSFER_MS");
        return (p != nullptr && p[0] != '\0') ? std::max(0, std::atoi(p)) : 10;
    }();
    return v;
}

// LORR_STEP_PRED_FALLBACK_HOLD=1 — для свободных (counter==0, не в delay)
// агентов, чьё первое staged-действие (из predicted-горизонта) ActionModel
// отверг бы на actual state (predict_resolve), записываем W в staged.front()
// (хвост горизонта сохраняется). Simulator consume rule (staged.front()==W &&
// action==W → erase) сдвинет горизонт на следующий slot. Дешевле sync-resolve:
// без solver'а, только O(N) predict_resolve. Default OFF → byte-identical.
[[nodiscard]] bool step_pred_fallback_hold_enabled() {
    static bool inited = false;
    static bool enabled = false;
    if (!inited) {
        inited = true;
        const char *p = std::getenv("LORR_STEP_PRED_FALLBACK_HOLD");
        enabled = (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
    }
    return enabled;
}

// LORR_ASYNC_STEP_LNS=1 — worker крутит EPIBTX_LNS::solve вместо double-solve
// (см. async_step_planner.cpp). Дублируем чтение здесь: executor_dispatch.cpp
// решает по этому флагу, включать ли adaptive-бюджет и авто-лог.
[[nodiscard]] bool async_step_lns_enabled_here() {
    static bool inited = false;
    static bool enabled = false;
    if (!inited) {
        inited = true;
        // Зеркалит решение worker'а (async_step_planner.cpp): какие planner.type
        // реально гоняют LNS-солвер через make_planner (worker — источник истины).
        // env LORR_ASYNC_STEP_LNS задан → парсим; unset → LNS включён при LNS-типах
        // (см. список ниже). На флагмане (type=EPIBTX) unset → false → adaptive-бюджет
        // и heartbeat-лог НЕ активируются для non-LNS double-pass worker'а.
        // BUGFIX 2026-06-12: раньше unset хардкодился в true и РАСХОДИЛСЯ с worker'ом
        // (тот на флагмане давал false) → dispatch зря ужимал worker-deadline через
        // adaptive-контроллер (latent truncation 2-pass EPIBTX + dijkstra pre-solve
        // sub-budget) и спамил eval-stderr heartbeat'ом. Коммент «default ON зеркалит
        // worker» лгал. Теперь логика идентична worker'у.
        const char *p = std::getenv("LORR_ASYNC_STEP_LNS");
        if (p != nullptr && p[0] != '\0') {
            enabled = (p[0] != '0' || p[1] != '\0');
        } else {
            // ДОЛЖНО зеркалить worker'ову make_planner-диспетчеризацию: какие типы
            // реально занимают весь boundary MT-работой до end_time (EPIBTX_LNS single
            // LNS; PEPIBTX/PEPIBTX_LNS — MT-постройка раундами + опц. MT-LNS до
            // end_time). Иначе worker крутит до end_time, а dispatch считает его
            // non-LNS → adaptive-бюджет НЕ включается → budget=cap (=period·action_time
            // −20, ~280ms) → consume блокируется в wait_until > action_time →
            // Simulator::move штампует dead-tick'и (record_planned_movements в
            // timeout-loop) → переполнение chunked_planner_movements → SIGSEGV (так
            // падал MT-планер на fulfill-B).
            enabled = (straple::get_config().planner.type
                               == straple::PlannerType::EPIBTX_LNS ||
                       straple::get_config().planner.type
                               == straple::PlannerType::PEPIBTX_LNS ||
                       straple::get_config().planner.type
                               == straple::PlannerType::PEPIBTX);
        }
    }
    return enabled;
}

// LORR_STEP_USE_EXECUTOR=1 (default OFF) — в STEP режиме отдать решение GO/STOP
// реальному executor policy (executor.type) вместо «GO всем» из step-planner'а.
// Horizon-план планировщика уже лежит в env->staged_actions (синхронизирован из
// side-channel перед guard'ом); policy (флагман — PRIORITY_TPG) пересобирает
// reservation table из физического env->system_states и решает, кто ходит, по
// приоритету (PIBT-style), STOP'ая агентов с cell/swap-конфликтом. staged policy
// не переписывает (prefix-invariant). Reversible: при OFF поведение прежнее.
[[nodiscard]] bool step_use_executor_enabled() {
    static bool v = []() {
        const char *p = std::getenv("LORR_STEP_USE_EXECUTOR");
        if (p == nullptr || p[0] == '\0') {
            return false;
        }
        return p[0] != '0' || p[1] != '\0';
    }();
    return v;
}

// LORR_STEP_RAW_HORIZON=1 (default OFF) — полностью отключить executor-стадию в
// STEP/SYNC_STEP: ни executor policy (как при USE_EXECUTOR=OFF), ни универсальный
// head_conflict_guard. Simulator исполняет planner-horizon как есть (чистый
// EPIBTX-план без какой-либо executor-коррекции GO/STOP). Для изоляции: измерить
// вклад head_conflict_guard. Default OFF → guard работает как раньше.
[[nodiscard]] bool step_raw_horizon_enabled() {
    static bool v = []() {
        const char *p = std::getenv("LORR_STEP_RAW_HORIZON");
        if (p == nullptr || p[0] == '\0') {
            return false;
        }
        return p[0] != '0' || p[1] != '\0';
    }();
    return v;
}

// Нужен ли executor'у вызов process_new_plan перед next_command в STEP-делегации.
// PRIORITY_TPG / LOOKAHEAD / MICRO самодостаточны — их next_command пересобирает
// решение из env->system_states/staged_actions каждый тик. ROLLING / CHAIN_PUSH /
// SMART* строят executor->tpg ТОЛЬКО в своём process_new_plan (в STEP она
// пропущена), поэтому им нужно реконструировать plan из horizon и прогнать pnp на
// step boundary. DEFAULT (starter-kit, глобальный tpg + first_execution guard) не
// поддержан — слишком хрупкий для такого пути.
[[nodiscard]] bool executor_needs_step_pnp(straple::ExecutorType type) {
    switch (type) {
        case straple::ExecutorType::ROLLING:
        case straple::ExecutorType::CHAIN_PUSH:
        case straple::ExecutorType::SMART:
        case straple::ExecutorType::SMART_CHAIN:
        case straple::ExecutorType::SMART_ADAPT:
        case straple::ExecutorType::SMART_BEST: {
            return true;
        }
        default: {
            return false;
        }
    }
}

// LORR_STEP_PLANNER_LOG=1 — печатать в stderr периодический heartbeat
// (когда worker завершается + насколько main блокируется на boundary +
// оценка induced dead ticks). Авто-включается если LNS включён.
[[nodiscard]] bool step_planner_log_enabled() {
    static bool v = []() {
        const char *p = std::getenv("LORR_STEP_PLANNER_LOG");
        if (p != nullptr && p[0] != '\0') {
            return p[0] != '0' || p[1] != '\0';
        }
        return false;
    }();
    return v || async_step_lns_enabled_here();
}

[[nodiscard]] int step_planner_log_period() {
    static int v = []() {
        const char *p = std::getenv("LORR_STEP_PLANNER_LOG_PERIOD");
        const int n = (p != nullptr && p[0] != '\0') ? std::atoi(p) : 0;
        return n > 0 ? n : 500;
    }();
    return v;
}

// Аккумуляторы heartbeat-лога STEP-worker'а + инструментация последнего launch-окна.
// Budget-контроллера больше нет (deadline-модель, см. step_coop_yield_enabled):
// last_launch_window_ms — оценка wall-окна worker'а до следующего harvest (coop) либо
// легаси-бюджет (coop=0); пишется в per-boundary событие (out.json «budget_ms», CSV).
struct StepWorkerHeartbeat {
    int last_launch_window_ms = -1;
    // Тайминги последнего launch (persistent): launch-тик живёт МЕЖДУ boundary-emit'ами
    // (per-boundary stat к моменту emit уже сброшен), поэтому в событие идут эти копии.
    long last_predict_states_ms = 0;
    long last_fill_robots_ms = 0;

    // Аккумуляторы heartbeat (с прошлого лог-вывода).
    long long boundaries = 0;
    long long got_async_count = 0;
    long long stale_count = 0;
    long long cold_sync_count = 0;
    long long dead_ticks_est = 0;
    double worker_ms_sum = 0.0;
    long worker_ms_max = 0;
    double sync_consume_ms_sum = 0.0;
    long sync_consume_ms_max = 0;
    long long last_log_boundary = 0;
};
StepWorkerHeartbeat &step_worker_heartbeat() {
    static StepWorkerHeartbeat c;
    return c;
}


// Capture timings внутри одной boundary.
struct StepBoundaryStat {
    long async_solve_wall_ms = -1;
    long sync_consume_ms = 0;
    long predict_states_ms = 0;
    long fill_robots_ms = 0;
    long total_after_guard_ms = 0;
    bool got_async = false;
    bool used_cold_sync = false;
    int  horizon_size_n = 0;
    int  rejects_at_this_tick = 0;  // через predict_resolve oracle
    // Predict-divergence на ЭТОМ boundary: сравнение того, что планер ПРЕДСКАЗАЛ на
    // launch (step_async_last_predicted() = S_L, predicted boundary-state), с ACTUAL
    // state, когда план начинает исполняться. STEP → предсказание на period вперёд;
    // LEAD_STEP → на X (lead) вперёд (короче горизонт, меньше расхождение); SYNC_STEP —
    // не сюда (solve на факте, divergence≡0). -1 = не мерян (не warm / нет snapshot).
    int  predict_compared = -1;    // сколько агентов сравнено (pred.location>=0)
    int  pred_pos_miss = 0;        // location != predicted
    int  pred_dir_miss = 0;        // orientation != predicted
    int  pred_node_miss = 0;       // (cell,ori)-вершина != predicted (pos OR dir)
    long pred_manhattan_sum = 0;   // Σ manhattan(actual, predicted) по разошедшимся
    int  pred_manhattan_max = 0;   // худший агент
};
StepBoundaryStat &step_current_boundary_stat() {
    static StepBoundaryStat s;
    return s;
}

// =====================================================================
// EXEC_DIAG state и helpers.
// =====================================================================
struct ExecDiag {
    // Cumulative counters (с начала run'а).
    int  total_ticks = 0;
    long long total_agent_ticks = 0;

    // Plans (staged contents).
    long long empty_staged_agent_ticks = 0;     // staged[i].empty()
    long long w_intended_agent_ticks = 0;       // staged[i].front() == W
    long long f_intended_agent_ticks = 0;       // staged[i].front() == FW
    long long rotate_intended_agent_ticks = 0;  // staged[i].front() == CR or CCR

    // Agent state.
    long long delay_agent_ticks = 0;            // s.delay.inDelay
    long long mid_primitive_agent_ticks = 0;    // counter mid
    long long no_goal_agent_ticks = 0;          // goal_locations[i] empty
    long long invalid_location_agent_ticks = 0; // location < 0 — broken state

    // Movement.
    long long moved_agent_ticks = 0;            // loc or ori changed from prev
    std::vector<int> consecutive_stuck;
    std::vector<int> max_stuck;
    std::vector<int> total_moves_per_agent;
    std::vector<int> prev_location;
    std::vector<int> prev_orientation;

    int last_checkpoint_ts = -1;
};

ExecDiag &exec_diag_state() {
    static ExecDiag d;
    return d;
}

void exec_diag_update(SharedEnvironment *env,
                       const std::vector<std::vector<::Action>> *staged) {
    if (env == nullptr) return;
    auto &d = exec_diag_state();
    const int n = env->num_of_agents;
    if (n <= 0) return;
    if (static_cast<int>(env->system_states.size()) < n) return;

    if (static_cast<int>(d.consecutive_stuck.size()) != n) {
        d.consecutive_stuck.assign(n, 0);
        d.max_stuck.assign(n, 0);
        d.total_moves_per_agent.assign(n, 0);
        d.prev_location.assign(n, -1);
        d.prev_orientation.assign(n, -1);
    }

    d.total_ticks++;
    d.total_agent_ticks += n;

    for (int i = 0; i < n; i++) {
        const size_t ui = static_cast<size_t>(i);
        const ::State &s = env->system_states[ui];

        // Plan contents.
        if (staged != nullptr && ui < staged->size()) {
            if ((*staged)[ui].empty()) {
                d.empty_staged_agent_ticks++;
            } else {
                const Action a = (*staged)[ui].front();
                if (a == Action::W) {
                    d.w_intended_agent_ticks++;
                } else if (a == Action::FW) {
                    d.f_intended_agent_ticks++;
                } else if (a == Action::CR || a == Action::CCR) {
                    d.rotate_intended_agent_ticks++;
                }
            }
        } else {
            d.empty_staged_agent_ticks++;
        }
        // Agent state.
        if (s.delay.inDelay) {
            d.delay_agent_ticks++;
        }
        if (s.counter.count > 0 && s.counter.count < s.counter.maxCount &&
                s.current_action != Action::NA && s.current_action != Action::W) {
            d.mid_primitive_agent_ticks++;
        }
        if (ui >= env->goal_locations.size() || env->goal_locations[ui].empty()) {
            d.no_goal_agent_ticks++;
        }
        if (s.location < 0) {
            d.invalid_location_agent_ticks++;
        }
        // Movement.
        const bool first_tick = (d.prev_location[i] == -1);
        const bool moved = !first_tick &&
                            (d.prev_location[i] != s.location ||
                             d.prev_orientation[i] != s.orientation);
        if (moved) {
            d.moved_agent_ticks++;
            d.total_moves_per_agent[i]++;
            d.consecutive_stuck[i] = 0;
        } else if (!first_tick) {
            d.consecutive_stuck[i]++;
            if (d.consecutive_stuck[i] > d.max_stuck[i]) {
                d.max_stuck[i] = d.consecutive_stuck[i];
            }
        }
        d.prev_location[i] = s.location;
        d.prev_orientation[i] = s.orientation;
    }
}

void exec_diag_checkpoint(SharedEnvironment *env) {
    if (env == nullptr) return;
    auto &d = exec_diag_state();
    const int n = env->num_of_agents;
    if (n <= 0) return;
    const int ts = env->system_timestep;
    if (ts <= 0 || ts == d.last_checkpoint_ts) return;
    if (ts % 4000 != 0) return;
    d.last_checkpoint_ts = ts;

    const double total = static_cast<double>(std::max<long long>(1, d.total_agent_ticks));
    const double empty_pct  = 100.0 * static_cast<double>(d.empty_staged_agent_ticks) / total;
    const double w_pct      = 100.0 * static_cast<double>(d.w_intended_agent_ticks) / total;
    const double f_pct      = 100.0 * static_cast<double>(d.f_intended_agent_ticks) / total;
    const double rot_pct    = 100.0 * static_cast<double>(d.rotate_intended_agent_ticks) / total;
    const double delay_pct  = 100.0 * static_cast<double>(d.delay_agent_ticks) / total;
    const double mid_pct    = 100.0 * static_cast<double>(d.mid_primitive_agent_ticks) / total;
    const double nogoal_pct = 100.0 * static_cast<double>(d.no_goal_agent_ticks) / total;
    const double moved_pct  = 100.0 * static_cast<double>(d.moved_agent_ticks) / total;
    const double inv_loc_pct= 100.0 * static_cast<double>(d.invalid_location_agent_ticks) / total;

    int stuck_4000 = 0, stuck_2000 = 0, stuck_1000 = 0, stuck_500 = 0;
    int never_moved = 0;
    int max_stuck_ever = 0;
    long long total_moves_sum = 0;
    int min_agent_moves = INT_MAX, max_agent_moves = 0;
    for (int i = 0; i < n; i++) {
        if (d.consecutive_stuck[i] >= 4000) stuck_4000++;
        else if (d.consecutive_stuck[i] >= 2000) stuck_2000++;
        else if (d.consecutive_stuck[i] >= 1000) stuck_1000++;
        else if (d.consecutive_stuck[i] >= 500) stuck_500++;
        if (d.max_stuck[i] > max_stuck_ever) max_stuck_ever = d.max_stuck[i];
        if (d.total_moves_per_agent[i] == 0) never_moved++;
        total_moves_sum += d.total_moves_per_agent[i];
        if (d.total_moves_per_agent[i] < min_agent_moves) min_agent_moves = d.total_moves_per_agent[i];
        if (d.total_moves_per_agent[i] > max_agent_moves) max_agent_moves = d.total_moves_per_agent[i];
    }
    if (min_agent_moves == INT_MAX) min_agent_moves = 0;
    const double stuck_4000_pct      = 100.0 * stuck_4000 / n;
    const double stuck_2000_plus_pct = 100.0 * (stuck_4000 + stuck_2000) / n;
    const double stuck_1000_plus_pct = 100.0 * (stuck_4000 + stuck_2000 + stuck_1000) / n;
    const double stuck_500_plus_pct  = 100.0 * (stuck_4000 + stuck_2000 + stuck_1000 + stuck_500) / n;
    const double never_moved_pct     = 100.0 * never_moved / n;
    const double avg_moves_per_agent = static_cast<double>(total_moves_sum) / n;

    char buf[4096];
    std::snprintf(buf, sizeof(buf),
            "[EXEC_DIAG t=%d N=%d cum_ticks=%d]\n"
            "  plans: empty=%.1f%% W=%.1f%% F=%.1f%% Rot=%.1f%% (sum=%.1f%%)\n"
            "  state: in_delay=%.1f%% mid_primitive=%.1f%% no_goal=%.1f%%(info) invalid_loc=%.2f%%\n"
            "  movement: moved=%.1f%% never_moved=%d(%.1f%%) avg_moves/agent=%.1f min=%d max=%d\n"
            "  stuck_consec: >=4000=%d(%.1f%%) >=2000=%d(%.1f%%) >=1000=%d(%.1f%%) >=500=%d(%.1f%%) max_ever=%d",
            ts, n, d.total_ticks,
            empty_pct, w_pct, f_pct, rot_pct, empty_pct + w_pct + f_pct + rot_pct,
            delay_pct, mid_pct, nogoal_pct, inv_loc_pct,
            moved_pct, never_moved, never_moved_pct, avg_moves_per_agent, min_agent_moves, max_agent_moves,
            stuck_4000, stuck_4000_pct,
            stuck_4000 + stuck_2000, stuck_2000_plus_pct,
            stuck_4000 + stuck_2000 + stuck_1000, stuck_1000_plus_pct,
            stuck_4000 + stuck_2000 + stuck_1000 + stuck_500, stuck_500_plus_pct,
            max_stuck_ever);
    LOG(EXEC, DEBUG, buf);

    // ASSERTs sorted by criticality (наиболее severe first). Каждый exit code
    // уникальный в диапазоне 70-79 (Linux exit code 0-255). Server logs exit
    // code → сразу понятно какой именно threshold упал. Все сопровождены
    // полным dump'ом всех метрик в message.
    //
    // Toggled через config.executor.enable_diag_asserts (env
    // LORR_EXEC_DIAG_ASSERTS=1). По умолчанию OFF — diag-метрики печатаются
    // в stderr (выше), но ASSERT'ы не убивают процесс. Полезно для локальных
    // бенчмарков, где false-positive 75/79 (low_movement / delay_anomaly)
    // ловятся на плотных или delay-heavy картах.
    if (!straple::get_config().executor.enable_diag_asserts) {
        return;
    }
    //
    // CRITICAL (system-wide breakage):
    if (inv_loc_pct > 0.0) {
        ASSERT(false, 70,
                std::string("[EXEC_DIAG CRIT-70 invalid_location] ") +
                std::to_string(inv_loc_pct) + "% agent-ticks с location < 0. State corruption. " + buf);
    }
    //
    // CATASTROPHIC (catch только если действительно всё умерло):
    if (never_moved_pct > 70.0) {
        ASSERT(false, 71,
                std::string("[EXEC_DIAG CRIT-71 never_moved] ") +
                std::to_string(never_moved_pct) + "% агентов НИ РАЗУ не двигались за " +
                std::to_string(ts) + " тиков. " + buf);
    }
    if (stuck_4000_pct > 80.0) {
        ASSERT(false, 72,
                std::string("[EXEC_DIAG CRIT-72 stuck>=4000] ") +
                std::to_string(stuck_4000_pct) + "% > 80%. Тотальный deadlock. " + buf);
    }
    if (empty_pct > 95.0) {
        ASSERT(false, 73,
                std::string("[EXEC_DIAG CRIT-73 empty_staged] ") +
                std::to_string(empty_pct) + "% > 95%. Planner полностью сломан. " + buf);
    }
    if (moved_pct < 1.0) {
        ASSERT(false, 75,
                std::string("[EXEC_DIAG CRIT-75 no_movement] moved=") +
                std::to_string(moved_pct) + "% < 1%. Симуляция фактически не идёт. " + buf);
    }
    // ASSERTs 74, 76, 77, 78, 79 удалены (delay/stuck/W/F пороги не fire'ятся —
    // только printout). Сервер может иметь legitimate large delay rate
    // (другой DelayConfig), много W (другой scheduler behavior) — это не bug.
}

// =====================================================================
// EXEC_DIAG — diagnostic submission helper.
//
// Цель: на eval-сервере у нас на fulfill-A падение в ~5x относительно
// local (17155 → 10572 за 30k ticks vs 17155 за 10k). Что-то на сервере
// режет throughput. Submission с этим diag'ом каждые 4000 ticks
// печатает в stderr сводку (empty_staged %, W_intended %, stuck agents)
// + ASSERT при превышении thresholds — server должен показать
// assertion message в submission output (warnings/eval log).
//
// Метрики:
//   empty_staged_pct — % agent-ticks где staged.empty(). planner не дал
//                      plan / план iстёк / cold-start.
//   w_intended_pct   — % agent-ticks где staged.front() == W. план есть,
//                      но это ожидание.
//   stuck>=K        — # агентов, которые НЕ двигались (loc+ori тот же)
//                      K тиков подряд. Симптом: deadlock / no plan /
//                      no task.
//
// Sorted by criticality (наиболее severe first):
//   STUCK_2K_PCT > 50% — > половины агентов не двигались 2000 тиков
//   EMPTY_STAGED > 80% — planner не работает
//   W_INTENDED   > 70% — планы есть, но почти все W
//   STUCK_500    > 80% — большинство мало двигаются (warning level)
[[nodiscard]] int forward_dest_cell(int loc, int ori, int rows, int cols) {
    if (loc < 0) {
        return -1;
    }
    const int row = loc / cols;
    const int col = loc % cols;
    switch (ori) {
        case 0: return (col + 1 < cols) ? loc + 1 : -1;
        case 1: return (row + 1 < rows) ? loc + cols : -1;
        case 2: return (col - 1 >= 0)   ? loc - 1 : -1;
        case 3: return (row - 1 >= 0)   ? loc - cols : -1;
        default: return -1;
    }
}

// Снимок ::State[i] «через action_cost тиков» используя
// `predict_resolve_external` как ActionModel-oracle на первый тик primitive
// (когда action committed): если oracle says action OK → apply over action_cost
// ticks; если reject (sweep/swap/chain conflict) → agent stays in W.
//
// Это значительно точнее наивного `forward_dest_cell` — учитывает inter-agent
// conflicts которые ActionModel будет catching. На rand-A это уменьшает
// pred_loc_mismatch и rejF на следующих boundaries.
//
// Mid-primitive агенты (counter > 0): primitive continue forced → predict
// result of primitive completion.
//
// Edge cases: F в стену / out-of-grid → forward_dest_cell возвращает -1
// → agent stays. Same for delay / W.
void predict_states_after_action_cost(
        SharedEnvironment *env,
        const std::vector<std::vector<::Action>> &sim_staged,
        const std::vector<ExecutionCommand> &agent_command,
        int action_cost,
        std::vector<::State> &out) {
    const int n = env->num_of_agents;
    const int rows = env->rows;
    const int cols = env->cols;
    const int map_sz = rows * cols;
    out.assign(static_cast<size_t>(n), ::State{});

    // 1. Собрать requested actions per agent (что Simulator попытается выполнить).
    std::vector<::Action> requested(static_cast<size_t>(n), Action::W);
    for (int i = 0; i < n; i++) {
        const size_t ui = static_cast<size_t>(i);
        if (ui >= env->system_states.size()) {
            continue;
        }
        const ::State &src = env->system_states[ui];
        // mid-primitive: forced continuation regardless of staged
        if (src.counter.count > 0 && src.counter.count < src.counter.maxCount &&
                src.current_action != Action::NA && src.current_action != Action::W) {
            requested[ui] = src.current_action;
            continue;
        }
        if (src.delay.inDelay) {
            requested[ui] = Action::W;
            continue;
        }
        if (ui < agent_command.size() && agent_command[ui] == ExecutionCommand::GO &&
                ui < sim_staged.size() && !sim_staged[ui].empty()) {
            requested[ui] = sim_staged[ui].front();
        } else {
            requested[ui] = Action::W;
        }
    }

    // 2. ActionModel oracle: predict_resolve_external — какие requested
    //    actions ActionModel реально approve в этом тике.
    std::vector<char> chose;
    straple::priority_tpg_executor::predict_resolve_external(
            env, env->system_states, requested, chose);

    // 3. Для каждого agent: apply approved action over action_cost ticks.
    //    Если rejected → agent остаётся в W (counter=0, original location).
    //    Mid-primitive forced continuation always (ActionModel автоматически
    //    forces при наличии current_action != NA).
    for (int i = 0; i < n; i++) {
        const size_t ui = static_cast<size_t>(i);
        const ::State src = (ui < env->system_states.size())
                ? env->system_states[ui]
                : ::State{};
        if (ui >= env->system_states.size()) {
            out[ui] = ::State{};
            continue;
        }
        // Если mid-primitive — primitive автоматически продолжается ActionModel'ем.
        // Predict: primitive завершится за (maxCount - count) тиков. За action_cost
        // тиков примитив гарантированно завершится (если ac >= maxCount - count,
        // что почти всегда, потому что boundary совпадает с primitive boundaries).
        bool is_mid_primitive = (src.counter.count > 0 &&
                                  src.counter.count < src.counter.maxCount &&
                                  src.current_action != Action::NA &&
                                  src.current_action != Action::W);

        ::Action eff = Action::W;
        if (is_mid_primitive) {
            // Forced continuation
            eff = src.current_action;
        } else {
            // Free agent: action approved by oracle?
            const bool approved = !chose.empty() && chose[ui];
            if (approved) {
                eff = requested[ui];
            } else {
                eff = Action::W;  // rejected by ActionModel oracle
            }
        }

        int new_loc = src.location;
        int new_ori = src.orientation;
        if (eff == Action::FW) {
            const int dest = forward_dest_cell(src.location, src.orientation, rows, cols);
            if (dest >= 0 && dest < map_sz &&
                    static_cast<size_t>(dest) < env->map.size() &&
                    env->map[static_cast<size_t>(dest)] == 0) {
                new_loc = dest;
            }
        } else if (eff == Action::CR) {
            new_ori = (src.orientation + 1) % 4;
        } else if (eff == Action::CCR) {
            new_ori = (src.orientation + 3) % 4;
        }

        ::State pred;
        pred.location = new_loc;
        pred.orientation = new_ori;
        pred.timestep = src.timestep + action_cost;
        pred.counter.count = 0;
        pred.counter.maxCount = src.counter.maxCount;
        pred.current_action = Action::NA;
        pred.delay.inDelay = 0;
        out[ui] = pred;
    }
}

// Multi-tick mini-simulator predict (Idea E): прогоняем action_cost тиков
// последовательно, на каждом — determine requested[i] / oracle resolve /
// apply chose с правильным staged consumption и mid-primitive continuation.
//
// В отличие от 1-tick predict выше:
//   1. Корректно handle'ит staged.front() = W (followed by F): после W
//      consumption agent делает F через 1 тик, и через ac тиков уже в
//      mid-F primitive. 1-tick predict treat'ит "W" как no movement → врёт.
//   2. Корректно фиксирует mid-primitive state на T+ac если agent
//      завершил primitive до конца интервала и начал новый. 1-tick predict
//      ставит counter=0 для всех → врёт в ≈8% случаев.
//   3. Игнорирует simulate_delay (stochastic) — это известное упрощение,
//      не вносит system-wide bias.
//
// Mirror Simulator.cpp consumption rules:
//   - pop staged.front() если movement произошёл (pre != cur).
//   - pop staged.front() если staged.front() = W AND actual = W.
//   - иначе НЕ pop (mid-primitive / rejected).
//
// Delay-стратегия предиктора — config world.predict_delay (PESSIMISTIC / OPTIMISTIC /
// SMART, см. config.hpp; легаси-алиас LORR_PREDICT_DELAY_PREFIX маппится в config.cpp).
// История дефолта: -3 (SMART) шипался planning-44/#73, откачен на PESSIMISTIC
// (fulfill-C +0.6% = шум, риск fulfill-A/B −3.3%; запрос пользователя 2026-07-13).
// 2026-07-20 (planning-54, запрос пользователя): дефолт снова SMART — единая delay-
// стратегия для STEP/LEAD_STEP; LEAD-калибровка (iron/bos/fulfill-B) велась на SMART.
// ⚠ валидировать fulfill-A/rand-A (STEP) на регресс (см. config.hpp WorldConfig).
// ВНИМАНИЕ: вероятностное моделирование НОВОГО delay (phantom) ОТВЕРГНУТО (iter13,
// −40..−65%). W-prefix модель — только для агентов УЖЕ в delay (детерминированно).

// Сколько тиков агент НЕПРЕРЫВНО находится в delay. Обновляется каждый тик в
// Executor::next_command (для всех режимов; дёшево). Даёт data-driven оценку
// оставшейся длительности delay (remaining = E[total] − age), т.к. remaining_delay
// планировщику недоступен (живёт только в DelayGenerator, Simulator-side).
std::vector<int> &step_delay_age() {
    static std::vector<int> v;
    return v;
}

// SMART-стратегия: ожидаемое оставшееся число delay-тиков.
// Conditional E[remaining | наблюдаем age-й тик delay] = E[total−age | total≥age],
// total~uniform{lo..hi} (Gaussian duration model рантайму не виден — State несёт
// только бракет). age ≤ lo: total∈{lo..hi} → (lo+hi)/2 − age. lo < age ≤ hi:
// total∈{age..hi} → (hi−age)/2, целочисленно вверх; age==hi → 0 (конец
// детерминирован, агент двинется на этом тике). age > hi — слившиеся
// back-to-back delay (DelayGenerator может переназначить в тот же тик) → 1.
[[nodiscard]] int predict_smart_delay_left(int delay_min, int delay_max, int age) {
    const int lo = delay_min > 0 ? delay_min : 1;
    const int hi = delay_max >= lo ? delay_max : lo;
    if (age <= lo) {
        return std::max(0, (lo + hi) / 2 - age);
    }
    if (age > hi) {
        return 1;
    }
    return (hi - age + 1) / 2;
}

// Ручки physical-fidelity предиктора живут в config (см. WorldConfig в config.hpp):
//   world.predict_guard (LORR_PREDICT_GUARD, default ON) — head_conflict_guard-реплика
//     на каждом предсказанном тике (реальный Executor::next_command гоняет guard
//     каждый тик — предикт стопает head-on так же);
//   world.predict_stale_flush (LORR_PREDICT_STALE_FLUSH, default ON) — реплика
//     per-tick STALE_FLUSH (см. Executor::next_command ниже);
//   world.validate (LORR_WORLD_VALIDATE, default ON) — World::validate() на входе
//     предикта, после каждого предсказанного тика и на full-state капчере
//     реального тика (observe_tick).
// Вердикт оракула для mid-primitive continuation уважается БЕЗУСЛОВНО (это
// корректность, не ручка): реальный result_state ПАУЗИТ начатый примитив при
// decided W, а безусловное завершение сводило двух агентов в одну клетку
// (задача 57: дыра mid-primitive, коллапс LEAD X=7). Прежний cell-level
// финализатор (LORR_PREDICT_COLLISION_FINALIZE) стал не нужен и удалён.

// Продвигает predicted-состояние ВСЕХ агентов на ОДИН тик — единый строительный блок
// предсказания (multitick = вызвать N раз). На каждый тик: собрать requested (mid-primitive
// continuation / delay-W / staged.front() для свободных), опц. head_conflict_guard, ActionModel
// oracle (predict_resolve), применить одобренные действия (start/continue/complete примитива),
// консумить staged, отсчитать delay. Мутирует cur / staged / delay_left; requested и chose —
// переиспользуемые scratch-буферы (переданы снаружи, чтобы не аллоцировать каждый тик).
// freeze_delayed=true → агент в delay ЗАМОРОЖЕН: counter не растёт (Simulator: in-delay →
// forced W → counter стоит); false (STEP-дефолт PESSIMISTIC) → mid-primitive инкрементит
// counter и в delay. Вердикт оракула для mid-primitive continuation уважается всегда
// (отвергнут → пауза примитива, как реальный result_state при decided W) — предсказанная
// конфигурация валидна by construction (никакие два агента не делят клетку/box).
void predict_advance_one_tick(
        int agent_count,
        int rows,
        int cols,
        const std::vector<int> &grid_map,
        std::vector<::State> &cur,
        std::vector<std::vector<::Action>> &staged,
        std::vector<int> &delay_left,
        const std::vector<ExecutionCommand> &agent_command,
        bool guard_enabled,
        bool freeze_delayed,
        std::vector<::Action> &requested,
        std::vector<char> &chose,
        bool stale_flush) {
    const int n = agent_count;
    const int map_sz = rows * cols;

    for (int i = 0; i < n; i++) {
        const ::State &s = cur[static_cast<size_t>(i)];
        const bool mid_primitive = (s.counter.count > 0 &&
                                     s.counter.count < s.counter.maxCount &&
                                     s.current_action != Action::NA &&
                                     s.current_action != Action::W);
        // Замороженный delayed-агент стоит — оракул должен видеть его wait-box,
        // а не фантомное continuation-движение (иначе соседи получают одобрение
        // в пространство, которое он реально занимает). STEP-дефолт
        // (freeze_delayed=false) сюда не заходит — байт-в-байт.
        if (freeze_delayed && delay_left[static_cast<size_t>(i)] > 0) {
            requested[static_cast<size_t>(i)] = Action::W;
            continue;
        }
        if (mid_primitive) {
            requested[static_cast<size_t>(i)] = s.current_action;
            continue;
        }
        if (delay_left[static_cast<size_t>(i)] > 0) {
            requested[static_cast<size_t>(i)] = Action::W;
            continue;
        }
        const size_t ui = static_cast<size_t>(i);
        if (ui < agent_command.size() && agent_command[ui] == ExecutionCommand::GO &&
                !staged[ui].empty()) {
            requested[ui] = staged[ui].front();
        } else {
            requested[ui] = Action::W;
        }
    }

    // Настоящий head_conflict_guard на predicted состоянии (как в реальном
    // Executor::next_command) — env-независимое ЯДРО гарда напрямую на predicted
    // (cur, staged), без env-workspace и без дублирования логики. Блокированные
    // head-on free-F получают W (ядро пишет staged.front()=W + agent_command=STOP).
    if (guard_enabled) {
        std::vector<ExecutionCommand> guard_cmd(static_cast<size_t>(n),
                                                ExecutionCommand::GO);
        straple::apply_head_conflict_guard_core(cur, staged, guard_cmd,
                                                n, rows, cols, nullptr);
        for (int i = 0; i < n; i++) {
            if (guard_cmd[static_cast<size_t>(i)] != ExecutionCommand::GO) {
                requested[static_cast<size_t>(i)] = Action::W;
            }
        }
    }

    straple::priority_tpg_executor::predict_resolve_external(
            rows, cols, grid_map, cur, requested, chose);

    // Advance per-agent независим (мутации только своих cur[i]/staged[i]/
    // delay_left[i], решения chose/requested — const) → параллелится
    // байт-в-байт (utils/parallel_for.hpp).
    straple::parallel_for_agents(static_cast<size_t>(n), [&](size_t begin, size_t end) {
    for (size_t agent_index = begin; agent_index < end; agent_index++) {
        const size_t ui = agent_index;
        ::State pre = cur[ui];
        ::State &s = cur[ui];

        const bool in_delay_now = delay_left[ui] > 0;
        ::Action act = Action::W;
        if (in_delay_now) {
            act = Action::W;
        } else if (!chose.empty() && chose[ui]) {
            act = requested[ui];
        } else {
            act = Action::W;
        }

        const bool mid_primitive = (pre.counter.count > 0 &&
                                     pre.counter.count < pre.counter.maxCount &&
                                     pre.current_action != Action::NA &&
                                     pre.current_action != Action::W);

        // Заморозка delayed гейтится freeze_delayed (LEAD_STEP mid-period и
        // не-PESSIMISTIC delay-модели морозят, физически верно — чинит коллапс LEAD
        // на delay-картах). PESSIMISTIC-дефолт НЕ морозит: mid-primitive инкрементит
        // counter и в delay — #75/#77; безусловная заморозка на eval #78 = −0.177
        // (fulfill-A −8.5%, rand-A −5.5%).
        const bool frozen = freeze_delayed && in_delay_now;

        if (mid_primitive) {
            // Отвергнутый оракулом continuation паузит примитив — как реальный
            // result_state при decided W (counter замирает, staged не консумится).
            const bool continuation_approved = !chose.empty() && chose[ui] != 0;
            if (!frozen && continuation_approved) {
                s.counter.count++;
                if (s.counter.count >= s.counter.maxCount) {
                    if (s.current_action == Action::FW) {
                        const int dest = forward_dest_cell(s.location, s.orientation,
                                                            rows, cols);
                        if (dest >= 0 && dest < map_sz &&
                                static_cast<size_t>(dest) < grid_map.size() &&
                                grid_map[static_cast<size_t>(dest)] == 0) {
                            s.location = dest;
                        }
                    } else if (s.current_action == Action::CR) {
                        s.orientation = (s.orientation + 1) % 4;
                    } else if (s.current_action == Action::CCR) {
                        s.orientation = (s.orientation + 3) % 4;
                    }
                    s.counter.count = 0;
                    s.current_action = Action::NA;
                }
            }
        } else if (act != Action::W) {
            s.current_action = act;
            s.counter.count = 1;
            if (s.counter.count >= s.counter.maxCount) {
                if (act == Action::FW) {
                    const int dest = forward_dest_cell(s.location, s.orientation,
                                                        rows, cols);
                    if (dest >= 0 && dest < map_sz &&
                            static_cast<size_t>(dest) < grid_map.size() &&
                            grid_map[static_cast<size_t>(dest)] == 0) {
                        s.location = dest;
                    }
                } else if (act == Action::CR) {
                    s.orientation = (s.orientation + 1) % 4;
                } else if (act == Action::CCR) {
                    s.orientation = (s.orientation + 3) % 4;
                }
                s.counter.count = 0;
                s.current_action = Action::NA;
            }
        } else {
            s.counter.count = 0;
            s.current_action = Action::NA;
        }

        const bool moved = (pre.location != s.location) ||
                            (pre.orientation != s.orientation);
        const bool w_consumed = (!staged[ui].empty() &&
                                  staged[ui].front() == Action::W &&
                                  act == Action::W);
        if ((moved || w_consumed) && !staged[ui].empty()) {
            staged[ui].erase(staged[ui].begin());
        }

        // stale_flush: отвергнутый non-W front → W (съестся на СЛЕДУЮЩЕМ тике,
        // ровно как реальный STALE_FLUSH в Executor::next_command: тик простоя +
        // тик на W, дальше следующее действие плана).
        if (stale_flush && !mid_primitive && !in_delay_now && act == Action::W &&
                requested[ui] != Action::W && !staged[ui].empty() &&
                staged[ui].front() != Action::W && staged[ui].front() != Action::NA) {
            staged[ui].front() = Action::W;
        }

        // W-prefix: отсчитываем delay-тики. Когда delay истёк — снимаем inDelay,
        // со следующего тика агент доигрывает движение по staged (точнее позиция).
        if (delay_left[ui] > 0) {
            delay_left[ui]--;
            if (delay_left[ui] == 0) {
                s.delay.inDelay = false;
            }
        }

        s.timestep++;
    }
    });
}

// Multitick predict — продвинуть predicted-состояние на action_cost тиков. Работает
// ТОЛЬКО через World: собрать локальный мир из живого env (единая декомпозиция
// build_world_agents_from_env), прокатить его World::predict(action_cost), разложить
// агентов обратно в ::State для потребителей launch-пути. Delay-стратегию /
// guard / stale-flush / validate predict() берёт сам из config world.*; отсюда
// протягиваются только STOP-команды (Agent.stop) и внешняя заморозка delayed
// (world.freeze_delayed, LEAD_STEP mid-period; X==period ≡ STEP → false,
// byte-identity со STEP-launch'ем).
void predict_states_after_action_cost_multitick(
        SharedEnvironment *env,
        const std::vector<std::vector<::Action>> &sim_staged_orig,
        const std::vector<ExecutionCommand> &agent_command,
        int action_cost,
        std::vector<::State> &out,
        bool freeze_delayed_primitives) {
    const int n = env->num_of_agents;

    static thread_local straple::bridge::detail::World world;
    world.tasks.clear();  // задачи предикту не нужны (waypoint-прогресс здесь не катаем)
    straple::bridge::detail::build_world_agents_from_env(
            world, *env, sim_staged_orig, step_delay_age());
    world.freeze_delayed = freeze_delayed_primitives;

    for (int i = 0; i < n; i++) {
        const size_t ui = static_cast<size_t>(i);
        straple::bridge::detail::Agent &world_agent = world.agents[ui];
        if (ui < agent_command.size()
                && agent_command[ui] != ExecutionCommand::GO) {
            world_agent.stop = true;
        }
    }

    world.predict(action_cost);

    out.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; i++) {
        const size_t ui = static_cast<size_t>(i);
        const straple::bridge::detail::Agent &world_agent = world.agents[ui];
        ::State &state = out[ui];
        state.location = world_agent.location;
        state.timestep = world.tick;
        state.orientation = world_agent.orientation;
        state.counter.count = world_agent.counter_count;
        state.counter.maxCount = world.action_cost;
        state.delay.inDelay = world_agent.in_delay;
        state.delay.minDelay = world.delay_min;
        state.delay.maxDelay = world.delay_max;
        state.current_action = world_agent.current_action;
    }
}

void emit_step_planner_event_if_enabled(
        SharedEnvironment *env,
        long async_solve_ms,
        long sync_consume_ms,
        bool used_async,
        bool used_cold_sync,
        const std::vector<std::vector<::Action>> &sim_staged,
        int boundary_calls_in_run,
        int total_calls_in_run,
        int non_boundary_calls_in_run) {
    (void)env;
    (void)async_solve_ms;
    (void)sync_consume_ms;
    (void)used_async;
    (void)used_cold_sync;
    (void)sim_staged;
    (void)boundary_calls_in_run;
    (void)total_calls_in_run;
    (void)non_boundary_calls_in_run;
#ifdef LORR_HAS_STEP_PLANNER_EVENTS_SINK
    if (env == nullptr || env->step_planner_events_sink == nullptr) {
        return;
    }
    const int n = env->num_of_agents;
    int agents_with_staged = 0;
    int agents_empty_staged = 0;
    int total_staged_size = 0;
    for (int i = 0; i < n; i++) {
        const size_t ui = static_cast<size_t>(i);
        if (ui >= sim_staged.size() || sim_staged[ui].empty()) {
            agents_empty_staged++;
        } else {
            agents_with_staged++;
            total_staged_size += static_cast<int>(sim_staged[ui].size());
        }
    }
    nlohmann::ordered_json ev;
    ev["tick"] = env->system_timestep;
    ev["n"] = n;
    ev["used_async"] = used_async;
    ev["used_cold_sync"] = used_cold_sync;
    ev["async_solve_ms"] = async_solve_ms;
    ev["budget_ms"] = step_worker_heartbeat().last_launch_window_ms;
    ev["predict_states_ms"] = step_worker_heartbeat().last_predict_states_ms;
    ev["fill_robots_ms"] = step_worker_heartbeat().last_fill_robots_ms;
    // Predict-divergence: насколько actual state разошёлся с тем, что планер ПРЕДСКАЗАЛ
    // (S_L), когда его план начинает исполняться. STEP=предсказание на period, LEAD=на X.
    // predict_compared=-1 → не мерян (cold/SYNC). Доли (%) считаются в анализе как
    // pred_*_miss / predict_compared.
    {
        const auto &bstat = step_current_boundary_stat();
        ev["predict_compared"] = bstat.predict_compared;
        ev["pred_pos_miss"] = bstat.pred_pos_miss;
        ev["pred_dir_miss"] = bstat.pred_dir_miss;
        ev["pred_node_miss"] = bstat.pred_node_miss;
        ev["pred_manhattan_sum"] = bstat.pred_manhattan_sum;
        ev["pred_manhattan_max"] = bstat.pred_manhattan_max;
    }
    ev["sync_consume_ms"] = sync_consume_ms;
    ev["agents_with_staged"] = agents_with_staged;
    ev["agents_empty_staged"] = agents_empty_staged;
    ev["avg_staged_size"] = agents_with_staged > 0
            ? static_cast<double>(total_staged_size) / agents_with_staged
            : 0.0;
    ev["boundary_calls"] = boundary_calls_in_run;
    ev["non_boundary_calls"] = non_boundary_calls_in_run;
    ev["total_calls"] = total_calls_in_run;
    env->step_planner_events_sink->push_back(std::move(ev));
#endif
}

// LORR_STEP_PERIOD=N — период вызова планнера в STEP-режиме: boundary каждые N
// тиков вместо action_cost. Меньший период = планнер пересчитывает чаще на более
// свежем (короче-предсказанном) состоянии → меньше prediction-divergence на
// плотных коридорных картах (fulfill-C). N<=0 / unset → period = action_cost
// (байт-в-байт прежний flagship). Период единый для consume-boundary,
// launch-gating, глубины предсказания и worker-бюджета (когерентно).
//
// LORR_STEP_PERIOD_RANDOM_ONLY=N — тот же короткий период, но применяется ТОЛЬКО
// на RANDOM картах (map-split гейт, паттерн *_RANDOM_ONLY). default 0 = off.
//
// Данные (loop_ideas/pertick_replan, EPIBTX(3), 10k тиков):
//   iter1 dense: rand +9.0% (rand-B +18%, rand-A +13.8%), НО maze −29% → нельзя глобально.
//   iter2 fulfill: period=1 КАТАСТРОФА — fulfill-A краш (planner-gridlock), B −42.7%,
//     C −62.3% (wait_share 0.66). Причина НЕ budget, а physics action_cost=10: агент
//     90% времени mid-primitive (примитив = 10 тиков), period<action_cost репланит его
//     каждый тик → «no valid continuation op» → WWW-flood → gridlock. Потому WAREHOUSE
//     из гейта ИСКЛЮЧЁН (короткий период вреден на высоком action_cost).
// Гейт оставлен RANDOM-only: там action_cost ниже и budget на 1500 агентов хватает,
// per-tick реально лечит delay-расфазировку. Явный LORR_STEP_PERIOD имеет приоритет.
//
// LORR_STEP_PERIOD_SMALL_MAPS=N — короткий период (per-tick планировщик) на картах
// {RANDOM, ROOM}, где он выигрывает над флагманом. Основа per-tick режима (infinity_dense.md):
// каждый тик async-predict solve от свежего состояния + depth=4 + сильная inertia
// (LORR_EPIBTX_INHERIT_BONUS=256, гасит coordination-thrashing на плотных). vs РЕАЛЬНЫЙ
// флагман (override-on, SYNC на малых): room +14.6%, rand +14.2%. SIMPLE(tunnel −22%)/MAZE(−6.5%)
// ИСКЛЮЧЕНЫ — там флагманский SYNC сильнее. WAREHOUSE/IRON не трогаем (per-tick краш,
// mid-primitive gridlock при action_cost=10). Budget OK (solve ≤22ms << 100ms).
// default 0 = off. Приоритет: LORR_STEP_PERIOD > SMALL_MAPS > RANDOM_ONLY.
[[nodiscard]] int step_boundary_period(int action_cost) {
    static const int override_period = []() {
        const char *p = std::getenv("LORR_STEP_PERIOD");
        if (p == nullptr || p[0] == '\0') {
            return 0;
        }
        return std::atoi(p);
    }();
    if (override_period > 0) {
        return override_period;
    }
    const straple::MapType map_type = straple::get_map_type();
    static const int small_maps_period = []() {
        const char *p = std::getenv("LORR_STEP_PERIOD_SMALL_MAPS");
        if (p == nullptr || p[0] == '\0') {
            return 0;
        }
        return std::atoi(p);
    }();
    if (small_maps_period > 0
            && (map_type == straple::MapType::RANDOM
                || map_type == straple::MapType::ROOM)) {
        return small_maps_period;
    }
    static const int gated_period = []() {
        const char *p = std::getenv("LORR_STEP_PERIOD_RANDOM_ONLY");
        if (p == nullptr || p[0] == '\0') {
            return 0;
        }
        return std::atoi(p);
    }();
    if (gated_period > 0 && map_type == straple::MapType::RANDOM) {
        return gated_period;
    }
    return std::max(1, action_cost);
}

// step_lead_ticks определён выше (перед collect_movement_heatmap_from_execution),
// т.к. worker-aware гейты heatmap/dyn_gg используют его раньше по тексту.

} // namespace

// Запускается из Executor::next_command СРАЗУ после head_conflict_guard,
// если planner.mode == STEP, sim_staged_ptr != nullptr и текущий тик —
// step boundary. Снимает predicted state агентов «к следующему boundary» и
// отдаёт async planner'у задание.
void launch_async_step_solve_after_guard(
        SharedEnvironment *env,
        std::vector<std::vector<::Action>> *sim_staged_ptr,
        const std::vector<ExecutionCommand> &agent_command,
        int lead_override = 0) {
    namespace bridge = straple::bridge::detail;
    if (env == nullptr || sim_staged_ptr == nullptr) {
        return;
    }
    const int n = env->num_of_agents;
    if (n <= 0) {
        return;
    }
    const int action_cost = std::max(1, env->max_counter);
    const int action_time = std::max(1, env->action_time);
    // World-MT: launch-путь — единственный контекст, где predict/fill-циклы
    // параллелятся пулом (main-поток, solve-worker idle между harvest и submit).
    // Те же функции из scheduler-BG/planner-worker идут серийно (см.
    // utils/parallel_for.hpp — thread-identity защиты HM).
    const straple::ParallelForScope world_mt_scope;
    // Период boundary (LORR_STEP_PERIOD; default = action_cost). Predict-глубина
    // и launch-gating используют его же — когерентно с consume.
    const int boundary_period = step_boundary_period(action_cost);
    // predict_depth = число тиков от launch до consume-boundary. LEAD_STEP: X
    // (launch за X тиков до boundary). STEP при coop: launch на тике ПОСЛЕ
    // boundary (см. launch-гейт в Executor::next_command) → сюда приходит
    // lead_override = period−1. STEP легаси (coop=0) / period==1: launch на самом
    // boundary → lead_override=0 → depth = period.
    const int predict_depth = (lead_override > 0) ? lead_override : boundary_period;
    // Deadline-модель (coop, default): worker останавливает ТОЛЬКО
    // planner_solve_deadline, который harvest arm'ит на boundary-тике по факту.
    // end_time job'а — safety-cap (окно + слак) на случай, когда arm не случится
    // (конец прогона / планер без deadline-чеков): worker не крутится вечно.
    // worker_window_ms — честная оценка wall-времени до harvest (predict_depth
    // тиков × action_time); её используют ТОЛЬКО слайсеры фоновых подзадач
    // worker'а (tflow/dijkstra/GoalRows) через aux_deadline, не solve-выход.
    // Легаси (coop=0): прежняя budget-модель — worker выходит сам по end_time =
    // budget_ticks·action_time − 20, aux = тот же budget (байт-в-байт старый путь).
    // Окно worker'а тянется до ARM'а следующего harvest'а: predict_depth тиков до
    // boundary ПЛЮС ~80ms самого boundary-тика (move_tl − margin − transfer). Без
    // «+arm» слайсеры aux-подзадач теряли 80ms: GoalRows build на iron падал
    // 112→50ms/период → эвристика не покрывала цели → −50% throughput без freeze
    // (прогон 2026-07-20). С «+arm» — паритет с легаси budget = period·at − 20.
    const int arm_offset_ms = std::max(0, action_time - step_coop_yield_margin_ms()
            - step_coop_yield_transfer_ms());
    const int worker_window_ms =
            std::max(1, predict_depth) * action_time + arm_offset_ms;
    constexpr int kWorkerSafetySlackMs = 1000;
    const TimePoint launch_now = straple::get_now();
    TimePoint solve_deadline;
    TimePoint aux_deadline;
    if (step_coop_yield_enabled()) {
        solve_deadline = launch_now +
                std::chrono::milliseconds(worker_window_ms + kWorkerSafetySlackMs);
        aux_deadline = launch_now + std::chrono::milliseconds(worker_window_ms);
        step_worker_heartbeat().last_launch_window_ms = worker_window_ms;
    } else {
        const int budget_ticks = (lead_override > 0)
                ? std::min(lead_override + 1, boundary_period)
                : boundary_period;
        const int legacy_budget_ms = std::max(20, budget_ticks * action_time - 20);
        solve_deadline = launch_now + std::chrono::milliseconds(legacy_budget_ms);
        aux_deadline = solve_deadline;
        step_worker_heartbeat().last_launch_window_ms = legacy_budget_ms;
    }
    const TimePoint deadline = solve_deadline;
    const auto t_after_guard_start = std::chrono::steady_clock::now();
    auto &stat = step_current_boundary_stat();

    // Predict state «к следующему boundary T+ac»:
    //   - location, orientation: где будет агент после ac тиков.
    //   - counter (action_progress): на boundary primitive завершён → 0.
    //   - current_action: NA (clean slate для worker).
    // Используется ActionModel oracle на КАЖДЫЙ тик (predict_resolve_external)
    // — учитывает sweep collisions, swap, chain block; отвергнутый mid-primitive
    // continuation паузится (реплика result_state), а не форсится в dest.
    const auto t_predict_start = std::chrono::steady_clock::now();
    std::vector<::State> roll;
    if (zero_predict_enabled()) {
        // Zero-predict: планируем от РЕАЛЬНОГО текущего состояния (env->system_states),
        // без forward-предсказания на period тиков. Реальные counter/current_action
        // переносятся как есть → mid-primitive агенты попадают в EPIBTX как in-flight
        // (primitive_lock форсит продолжение примитива, init_seed_desires резервирует
        // их первыми), БЕЗ forward-roll. Снимок этого launch-state кладётся ниже в
        // step_async_last_predicted() (= S_L) и используется на следующем boundary
        // для re-sync handoff (next_command_step_planner, блок 2.4).
        roll.assign(static_cast<size_t>(n), ::State{});
        for (int i = 0; i < n; i++) {
            const size_t ui = static_cast<size_t>(i);
            if (ui < env->system_states.size()) {
                roll[ui] = env->system_states[ui];
            } else {
                roll[ui] = bridge::planning_state(env, i);
            }
        }
    } else if (async_step_singletick_predict()) {
        predict_states_after_action_cost(env, *sim_staged_ptr, agent_command, predict_depth, roll);
    } else {
        // freeze гейтится mid-period launch'ем (lead < period): предикт от тика внутри
        // периода замораживает примитивы delayed-агентов (planning-53). Launch ровно на
        // boundary (легаси STEP / LEAD X==period) → freeze=false, как исходный STEP.
        // STEP+coop передаёт lead_override=period−1 → mid-period → freeze=true.
        predict_states_after_action_cost_multitick(
                env, *sim_staged_ptr, agent_command, predict_depth, roll,
                /*freeze_delayed_primitives=*/lead_override > 0
                        && lead_override < boundary_period);
    }
    for (int i = 0; i < n; i++) {
        const size_t ui = static_cast<size_t>(i);
        bridge::clamp_agent_on_grid(env, roll[ui],
                "launch_async_step_solve_after_guard", i);
    }
    const auto t_predict_end = std::chrono::steady_clock::now();
    stat.predict_states_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            t_predict_end - t_predict_start).count();
    step_worker_heartbeat().last_predict_states_ms = stat.predict_states_ms;

    {
        auto &last_pred = step_async_last_predicted();
        last_pred.assign(static_cast<size_t>(n), {});
        for (int i = 0; i < n; i++) {
            const size_t ui = static_cast<size_t>(i);
            last_pred[ui].location = roll[ui].location;
            last_pred[ui].orientation = roll[ui].orientation;
            last_pred[ui].counter_count = roll[ui].counter.count;
            last_pred[ui].current_action = roll[ui].current_action;
        }
    }

    // Build World snapshot из predicted state. fill_robots_from_roll
    //    читает env->task_pool / curr_task_schedule / goal_locations —
    //    но ВНИМАНИЕ: на executor-side `exec_env` task data ПУСТАЯ
    //    (`sync_shared_env_executor` в unmodifiable CompetitionSystem.cpp
    //    заполняет только sim-state, task_manager.sync_shared_env идёт
    //    исключительно в planner-side env). Чтобы fill_robots_from_roll
    //    получил корректные target/priority, временно подменяем три поля из
    //    bridge::TaskDataCache (он же используется в next_command_micro_planner).
    //    RAII restorer возвращает поля назад.
    bool cache_was_valid = false;
    std::vector<std::vector<std::pair<int, int>>> saved_goal_locations;
    std::vector<int> saved_curr_task_schedule;
    TaskPool saved_task_pool;
    {
        std::lock_guard<std::mutex> guard(bridge::task_data_cache_mutex());
        const bridge::TaskDataCache &cache = bridge::get_task_data_cache();
        if (cache.valid) {
            cache_was_valid = true;
            saved_goal_locations = std::move(env->goal_locations);
            saved_curr_task_schedule = std::move(env->curr_task_schedule);
            saved_task_pool = std::move(env->task_pool);
            env->goal_locations = cache.goal_locations;
            env->curr_task_schedule = cache.curr_task_schedule;
            env->task_pool = cache.task_pool;
        }
    }
    if (!cache_was_valid) {
        // Bridge ещё не разу не успел сохранить task snapshot (теоретически
        // не должно случаться, т.к. process_new_plan был вызван до этого).
        // Безопасно выходим — пропускаем launch на этом boundary; следующий
        // boundary попробует снова.
        return;
    }
    struct EnvTaskRestorer {
        SharedEnvironment *env;
        std::vector<std::vector<std::pair<int, int>>> goal_locations;
        std::vector<int> curr_task_schedule;
        TaskPool task_pool;
        ~EnvTaskRestorer() {
            env->goal_locations = std::move(goal_locations);
            env->curr_task_schedule = std::move(curr_task_schedule);
            env->task_pool = std::move(task_pool);
        }
    };
    EnvTaskRestorer restorer{env, std::move(saved_goal_locations),
                             std::move(saved_curr_task_schedule),
                             std::move(saved_task_pool)};

    // Phase 3 (задача 59): та же коррекция стейл idx_next_loc до World.crossed_idx →
    // planner (STEP / LEAD_STEP async worker) целит свежий waypoint, а не пройденный
    // pickup. Мутация на by-value снапшоте (restorer вернёт env). Гейт
    // planner.fresh_goals (default-off → helper no-op → байт-в-байт).
    if (straple::get_config().planner.fresh_goals) {
        straple::bridge::detail::apply_world_fresh_idx(*env);
    }

    const auto t_fill_start = std::chrono::steady_clock::now();
    straple::World predicted_robots(static_cast<uint32_t>(n));
    bridge::fill_robots_from_roll(env, predicted_robots, roll);
    const auto t_fill_end = std::chrono::steady_clock::now();
    stat.fill_robots_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            t_fill_end - t_fill_start).count();
    step_worker_heartbeat().last_fill_robots_ms = stat.fill_robots_ms;

    // TrafficFlow guide: flow-поле пересчитывается ВНУТРИ async-worker'а
    // (AsyncStepPlanner::worker_loop) ПЕРЕД EPIBTX::solve — там же, где
    // EPIBTX::get_smart_dist_IMPL читает paths_ через get_alignment_score.
    // Один worker-поток владеет paths_ эксклюзивно (launch() ждёт завершения
    // предыдущего worker'а), поэтому compute→read race-free без блокировки
    // main thread'а. Здесь, на main thread'е, ничего не считаем — иначе
    // синхронный compute() съедал бы move_time_limit boundary-тика и голодал
    // background worker (см. step worker budget rationale ниже).

    // Передаём snapshot в worker по value (move). Worker дальше работает
    // автономно, env ему не нужен — кроме min_plan_steps (глубина sliding-window
    // для MSEPIBTX-семейства): вычисляем здесь из env и прокидываем в job, иначе
    // worker планировал бы MSEPIBTX на depth=1 (EPIBTX-семейство её игнорирует).
    async_step_planner_singleton().launch(std::move(predicted_robots), deadline,
                                          aux_deadline, env->system_timestep,
                                          bridge::compute_min_plan_steps(env));
    const auto t_after_guard_end = std::chrono::steady_clock::now();
    stat.total_after_guard_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            t_after_guard_end - t_after_guard_start).count();
}

// SYNC_STEP pipeline:
//
//   На step boundary T (system_timestep % action_cost == 0) — синхронно
//   зовём next_command_micro_planner в main thread'е (тот же путь, что
//   используется TICK режимом и cold-start'ом STEP'а). Solver работает
//   до своего собственного deadline'а ~= exec_time_limit. Никаких worker
//   threads, никакого busy-wait в Executor::next_command.
//
//   На non-boundary тиках — agent_command = GO для всех агентов; Simulator
//   консумит staged_actions, заполненный на boundary.
//
// Используется как baseline для STEP async pipeline (sanity) и как
// площадка для multi-thread clustering внутри inner solver'а (см.
// solution/readme/planners/next_sync_step_clustering.md).

// LORR_SYNC_STEP_FULL_BUDGET=1 (default OFF) — на step boundary даём
// синхронному solver'у ПОЛНЫЙ period-бюджет (boundary_period × action_time, как
// у легаси budget-модели async STEP-worker'а), а не per-tick exec_time_limit
// (~move_time_limit = action_time = 100ms). Мотивация: ни бенч, ни eval не
// делают realtime-sleep между simulator-тиками, поэтому синхронный solve может
// занять весь интервал между boundary'ями без вреда корректности (Simulator
// поглотит overrun как move_all_wait — те же dead ticks, что у STEP busy-wait).
// На fulfill (10000 агентов) EPIBTX double-solve ~170ms не влезает в 80ms
// (0.8×100) → partial/rejected план; full budget даёт solver'у то же окно, что
// и STEP-worker'у. Изолирует вклад бюджета в SYNC-deficit. OFF → прежний
// per-tick бюджет, байт-в-байт флагман.
//
// ВЕРДИКТ (2026-06-22, E1, bench_results/sync_fullbudget_e1_20260622/): РЫЧАГ
// ПРОВАЛИЛСЯ — делает ХУЖЕ. fulfill-A SYNC 14991 → 9902 (−34%). Полный budget
// ПОЧИНИЛ план (stuck 6.2%→0.02%), но throughput рухнул: синхронный solve >100ms
// триггерит Simulator::move_all_wait (Simulator.cpp:146-155, timestep+=steps) →
// съедает тики из бюджета 10000 (w 2.9M→16.1M, q4_q1 4.3→1.07). SYNC structurally
// не может заюзать больший бюджет synchronously. НЕ ВКЛЮЧАТЬ. Оставлен как
// артефакт ресёрча planning-1 (default-off, флагман не затрагивает).
[[nodiscard]] bool sync_step_full_budget_enabled() {
    static bool inited = false;
    static bool enabled = false;
    if (!inited) {
        inited = true;
        const char *p = std::getenv("LORR_SYNC_STEP_FULL_BUDGET");
        enabled = (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
    }
    return enabled;
}

void next_command_sync_step_planner(Executor *exe, int exec_time_limit,
                                    std::vector<ExecutionCommand> &agent_command) {
    SharedEnvironment *env = exe != nullptr ? exe->env : nullptr;
    if (env == nullptr) {
        return;
    }
    const int n = env->num_of_agents;
    if (n <= 0) {
        return;
    }

    static int last_boundary_ts = -1;
    const int action_cost = std::max(1, env->max_counter);
    // LORR_STEP_PERIOD=N — период вызова планнера и в SYNC_STEP (default =
    // action_cost; SYNC_STEP(N) = решать каждые N тиков). Бюджет SYNC_STEP по
    // умолчанию — синхронный solve до executor-дедлайна (exec_time_limit,
    // ~move_time_limit); период лишь управляет частотой пересчёта, не бюджетом.
    // LORR_SYNC_STEP_FULL_BUDGET=1 даёт solver'у полный period-бюджет (см. ниже).
    const int boundary_period = step_boundary_period(action_cost);
    const int current_timestep = env->system_timestep;
    const bool is_step_boundary = (current_timestep % boundary_period == 0)
            && (current_timestep != last_boundary_ts);

    if (static_cast<int>(agent_command.size()) < n) {
        agent_command.resize(static_cast<size_t>(n), ExecutionCommand::STOP);
    }

    if (!is_step_boundary) {
        for (int i = 0; i < n; i++) {
            agent_command[i] = ExecutionCommand::GO;
        }
        (void)exec_time_limit;
        return;
    }

    last_boundary_ts = current_timestep;
    // Механика predict-quality в SYNC_STEP: солвер получает ФАКТИЧЕСКОЕ
    // состояние boundary-тика, и staged применяется с этого же тика — промаха
    // предсказания нет по построению. Пишем нулевой round в общий sink
    // (CSV «pos miss %»=0), чтобы метрика честно отражала механику режима.
    straple::exec_trace::log_predict_quality(current_timestep, n, n, 0, 0, 0, 0, 0, -1);
    straple::predict_quality::record_round(current_timestep, n, n, 0, 0, 0, 0, 0, -1);
    int sync_budget = exec_time_limit;
    if (sync_step_full_budget_enabled()) {
        const int action_time = std::max(1, env->action_time);
        sync_budget = std::max(exec_time_limit, boundary_period * action_time);
    }
    next_command_micro_planner(exe, sync_budget, agent_command,
                               straple::get_config().planner.type);
    for (int i = 0; i < n; i++) {
        agent_command[i] = ExecutionCommand::GO;
    }
}

// PlannerMode::TICK + LORR_TICK_ADAPTIVE_COMMIT: коммитим joint-план как SYNC_STEP
// (re-solve ВСЕГО флота на primitive boundary, между boundary — GO по
// закоммиченному staged), НО дополнительно пере-решаем весь флот РАНО, если
// закоммиченный план разошёлся с реальностью (доля свободных агентов, чьё
// committed-действие ActionModel отверг бы на текущем state, > порога). Цель —
// best-of-both: реактивность TICK на волатильных картах (simple) + commitment/
// координация SYNC на стабильных (dense), БЕЗ per-agent cherry-pick (joint-opt
// сохранён, в отличие от stable_plan/freeze). Default-off.
//   LORR_TICK_COMMIT_RESOLVE_PCT: порог early-resolve (% reject от n). <0 →
//   только boundary (= чистый SYNC-commit на TICK-пути); 0 → resolve при любом
//   reject; иначе resolve при reject*100 > pct*n.
void next_command_tick_adaptive_commit(Executor *exe, int exec_time_limit,
                                       std::vector<ExecutionCommand> &agent_command) {
    SharedEnvironment *env = exe != nullptr ? exe->env : nullptr;
    if (env == nullptr) {
        return;
    }
    const int n = env->num_of_agents;
    if (n <= 0) {
        return;
    }
    if (static_cast<int>(agent_command.size()) < n) {
        agent_command.resize(static_cast<size_t>(n), ExecutionCommand::STOP);
    }

    static const int resolve_pct = []() {
        const char *p = std::getenv("LORR_TICK_COMMIT_RESOLVE_PCT");
        if (p == nullptr || p[0] == '\0') {
            return -1;
        }
        return std::atoi(p);
    }();

    static int last_solve_ts = -1;
    const int action_cost = std::max(1, env->max_counter);
    const int ts = env->system_timestep;
    bool resolve = (g_simulator_staged_ptr == nullptr) ||
                   ((ts % action_cost == 0) && (ts != last_solve_ts));

    if (!resolve && resolve_pct >= 0 && g_simulator_staged_ptr != nullptr) {
        auto &staged = *g_simulator_staged_ptr;
        std::vector<Action> intended(static_cast<size_t>(n), Action::W);
        for (int i = 0; i < n; i++) {
            const size_t ui = static_cast<size_t>(i);
            if (ui < staged.size() && !staged[ui].empty()) {
                intended[ui] = staged[ui].front();
            }
            if (ui < env->system_states.size() && env->system_states[ui].delay.inDelay) {
                intended[ui] = Action::W;
            }
        }
        std::vector<char> chose;
        straple::priority_tpg_executor::predict_resolve_external(
                env, env->system_states, intended, chose);
        int reject = 0;
        for (int i = 0; i < n; i++) {
            if (intended[i] != Action::W && !chose.empty() && !chose[i]) {
                reject++;
            }
        }
        if (reject * 100 > resolve_pct * n) {
            resolve = true;
        }
    }

    if (resolve) {
        last_solve_ts = ts;
        next_command_micro_planner(exe, exec_time_limit, agent_command,
                                   straple::get_config().planner.type);
    }
    for (int i = 0; i < n; i++) {
        agent_command[i] = ExecutionCommand::GO;
    }
}

// STEP_PLANNER pipeline (async, единственный режим):
//
//   На step boundary T (system_timestep % action_cost == 0):
//     - poll() готовый horizon от worker_run, запущенного на boundary T-ac.
//       Если есть → переписываем Simulator::staged_actions через
//       g_simulator_staged_ptr.
//       Если нет (worker ещё крутит) → wait_until короткое время; если так
//       и не получили — на cold-start fallback на синхронный
//       next_command_micro_planner (один раз на ttls), иначе оставляем
//       stale staged (Simulator продолжит по предыдущему горизонту).
//     - agent_command = GO для всех агентов (Simulator консумит staged).
//   На non-boundary тиках:
//     - agent_command = GO; Simulator продолжает текущий primitive.
//
// Async launch вынесен в launch_async_step_solve_after_guard, который
// вызывается из Executor::next_command после head_conflict_guard'а — чтобы
// predict использовал staged ПОСЛЕ guard'a (точнее).
void next_command_step_planner(Executor *exe, int exec_time_limit,
                                std::vector<ExecutionCommand> &agent_command) {
    SharedEnvironment *env = exe != nullptr ? exe->env : nullptr;
    if (env == nullptr) {
        return;
    }
    const int n = env->num_of_agents;
    if (n <= 0) {
        return;
    }

    // Начало move_tl-окна этого тика (cooperative deadline: planner выходит к t_step_tick_start
    // + move_tl − margin − transfer, executor ждёт до − margin). Берём точку входа
    // Executor::next_command (g_step_tick_start), а не get_now(): pre-harvest оверхед
    // boundary-тика уже часть move_tl-окна. См. step_coop_yield_enabled.
    const TimePoint t_step_tick_start =
            (g_step_tick_start != TimePoint{}) ? g_step_tick_start : straple::get_now();

    static int total_calls_in_run = 0;
    static int boundary_calls_in_run = 0;
    static int non_boundary_calls_in_run = 0;
    total_calls_in_run++;
    const int action_cost = std::max(1, env->max_counter);
    // LORR_STEP_PERIOD=N — период вызова планнера (default = action_cost). Единый
    // период для consume/launch/predict/budget (см. step_boundary_period).
    const int boundary_period = step_boundary_period(action_cost);
    const int current_timestep = env->system_timestep;
    const bool is_step_boundary = (current_timestep % boundary_period == 0)
            && (current_timestep != g_step_async_last_boundary_ts);

    if (static_cast<int>(agent_command.size()) < n) {
        agent_command.resize(static_cast<size_t>(n), ExecutionCommand::STOP);
    }

    // continuous scheduler (LORR_SCHEDULER_CONTINUOUS): публикуем свежий снапшот фоновому
    // воркеру КАЖДЫЙ тик, когда воркер свободен (worker_idle — иначе копия env/task_pool
    // на main-потоке впустую). Снапшот = СВЕЖИЕ real-позиции (system_states → curr_states,
    // т.к. scheduler читает curr_states, а не system_states) + task-данные из TaskDataCache.
    // Воркер сам пропускает пересчёт, если tick снапшота не изменился (состояние то же).
    if (straple::get_config().scheduler.continuous
            && straple::get_config().scheduler.mode == straple::SchedulerMode::BACKGROUND
            && straple::bridge::detail::async_scheduler_worker_idle()) {
        decltype(env->curr_states) saved_curr_states;
        decltype(env->goal_locations) saved_goal;
        decltype(env->curr_task_schedule) saved_sched;
        TaskPool saved_pool;
        bool ready = false;
        {
            std::lock_guard<std::mutex> guard(straple::bridge::detail::task_data_cache_mutex());
            const straple::bridge::detail::TaskDataCache &cache =
                    straple::bridge::detail::get_task_data_cache();
            if (cache.valid && env->system_states.size() == env->curr_states.size()) {
                saved_curr_states = std::move(env->curr_states);
                env->curr_states = env->system_states;   // real per-tick позиции
                saved_goal = std::move(env->goal_locations);
                saved_sched = std::move(env->curr_task_schedule);
                saved_pool = std::move(env->task_pool);
                env->goal_locations = cache.goal_locations;
                env->curr_task_schedule = cache.curr_task_schedule;
                env->task_pool = cache.task_pool;
                ready = true;
            }
        }
        if (ready) {
            if (straple::get_config().scheduler.continuous_releases) {
                const int na = env->num_of_agents;
                for (int a = 0; a < na
                        && a < static_cast<int>(env->curr_task_schedule.size())
                        && a < static_cast<int>(env->curr_states.size()); a++) {
                    const int task_id = env->curr_task_schedule[a];
                    if (task_id < 0) {
                        continue;
                    }
                    const auto it = env->task_pool.find(task_id);
                    if (it != env->task_pool.end() && !it->second.locations.empty()
                            && env->curr_states[a].location == it->second.locations.back()) {
                        env->curr_task_schedule[a] = -1;
                    }
                }
            }
            // continuous hard-commit (LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT): task-данные
            // снапшота стейл (кэш заморожен на прошлом gate'е), поэтому idx_next_loc
            // задачи агента, который мид-окно прошёл первый waypoint, ещё 0 → воркер
            // считает её переназначаемой и дёргает уже закоммиченного агента (хотя harness
            // его пинит validate_task_assignment). World наблюдает СВЕЖИЕ позиции и помнит
            // пройденный индекс (last_idx_) → правим idx_next_loc снапшота ВВЕРХ до crossed,
            // после чего СУЩЕСТВУЮЩИЙ guard `idx_next_loc>0 → is_taken` (build_straple_task_pool
            // + prepare_robots_and_task_pool) сам пинит задачу за владельцем — 0 scheduler-правок.
            // Мутация — на by-value снапшоте (env восстановится ниже). Идёт ПОСЛЕ
            // continuous_releases: done-агент уже schedule=-1 → tid<0 → пропущен (done бьёт
            // hard-commit). Эффект коммита harness-избыточен; меряем остаточную worker-solve-
            // нестабильность (Hungarian churn / reassign_cap-давление на fulfill). Тело
            // коррекции — общий helper apply_world_fresh_idx (тот же loop зовут Phase-3
            // planner-swap-сайты под planner.fresh_goals).
            if (straple::get_config().scheduler.continuous_hard_commit) {
                straple::bridge::detail::apply_world_fresh_idx(*env);
            }
            straple::bridge::detail::async_scheduler_submit_fresh(*env);
            env->curr_states = std::move(saved_curr_states);
            env->goal_locations = std::move(saved_goal);
            env->curr_task_schedule = std::move(saved_sched);
            env->task_pool = std::move(saved_pool);
        }
    }

    if (!is_step_boundary) {
        non_boundary_calls_in_run++;
        for (int i = 0; i < n; i++) {
            agent_command[i] = ExecutionCommand::GO;
        }
        (void)exec_time_limit;
        return;
    }

    boundary_calls_in_run++;
    g_step_async_last_boundary_ts = current_timestep;

    // === Trace: per-boundary stat reset.
    auto &stat = step_current_boundary_stat();
    stat = StepBoundaryStat{};

    // === Trace: predict accuracy (актуально только если warm).
    int pred_loc_mismatch = 0;
    int pred_ori_mismatch = 0;
    int pred_in_delay = 0;
    int pred_in_mid_primitive = 0;
    // Число агентов, чьё actual state разошлось с predicted (та же предикатная
    // логика, что у RESYNC: location / orientation / mid-primitive). Используется
    // для LORR_STEP_SYNC_RESOLVE_DIV (sync-пересчёт при высоком расхождении).
    int divergence_count = 0;
    if (g_step_async_warm) {
        auto &last_pred = step_async_last_predicted();
        if (static_cast<int>(last_pred.size()) == n) {
            // Механика predict-quality метрики (pos/ori/node miss + manhattan):
            // сравниваем то, что планер ПОЛУЧИЛ на launch (predicted state ЭТОГО
            // boundary, snapshot в step_async_last_predicted), с тем, что реально
            // на boundary, когда его план начинает исполняться. Пишем в тот же
            // sink, что log_predict_mismatch у DEFAULT-mode (predict* массивы в
            // out.json → CSV «pos miss %» / «node miss %» / «predict mh avg»);
            // сам log_predict_mismatch в STEP/SYNC_STEP заглушен (см.
            // Executor::process_new_plan). При LORR_EPIBTX_ZERO_PREDICT snapshot =
            // launch-state S_L → метрика меряет staleness за period (планер
            // получал S_L — семантика та же).
            int predict_compared = 0;
            int pred_node_mismatch = 0;
            long long pred_manhattan_sum = 0;
            int pred_manhattan_max = 0;
            int pred_worst_agent = -1;
            const int grid_cols = env->cols > 0 ? env->cols : 1;
            for (int i = 0; i < n; i++) {
                const size_t ui = static_cast<size_t>(i);
                if (ui >= env->system_states.size()) continue;
                const auto &actual = env->system_states[ui];
                const auto &pred = last_pred[ui];
                if (pred.location < 0) continue;
                predict_compared++;
                const bool loc_diff = (actual.location != pred.location);
                const bool ori_diff = (actual.orientation != pred.orientation);
                if (loc_diff) pred_loc_mismatch++;
                if (ori_diff) pred_ori_mismatch++;
                if (loc_diff || ori_diff) pred_node_mismatch++;
                if (loc_diff && actual.location >= 0) {
                    const int pred_row = pred.location / grid_cols;
                    const int pred_col = pred.location % grid_cols;
                    const int actual_row = actual.location / grid_cols;
                    const int actual_col = actual.location % grid_cols;
                    const int row_delta = pred_row > actual_row ? pred_row - actual_row
                                                                : actual_row - pred_row;
                    const int col_delta = pred_col > actual_col ? pred_col - actual_col
                                                                : actual_col - pred_col;
                    const int manhattan = row_delta + col_delta;
                    pred_manhattan_sum += manhattan;
                    if (manhattan > pred_manhattan_max) {
                        pred_manhattan_max = manhattan;
                        pred_worst_agent = i;
                    }
                }
                if (actual.delay.inDelay) pred_in_delay++;
                if (actual.counter.count > 0 &&
                        actual.counter.count < actual.counter.maxCount) {
                    pred_in_mid_primitive++;
                }
                const bool mid_actual = (actual.counter.count > 0 &&
                                          actual.counter.count < actual.counter.maxCount &&
                                          actual.current_action != Action::NA &&
                                          actual.current_action != Action::W);
                const bool mid_pred = (pred.counter_count > 0 &&
                                        pred.current_action != Action::NA &&
                                        pred.current_action != Action::W);
                if (loc_diff || ori_diff || mid_actual != mid_pred) {
                    divergence_count++;
                }
            }
            straple::exec_trace::log_predict_quality(current_timestep, n,
                    predict_compared, pred_loc_mismatch, pred_ori_mismatch,
                    pred_node_mismatch, pred_manhattan_sum, pred_manhattan_max,
                    pred_worst_agent);
            straple::predict_quality::record_round(current_timestep, n,
                    predict_compared, pred_loc_mismatch, pred_ori_mismatch,
                    pred_node_mismatch, pred_manhattan_sum, pred_manhattan_max,
                    pred_worst_agent);
            // В per-boundary stepPlanner-событие (out.json) — чтобы видеть траекторию
            // divergence во времени рядом с sync_consume/staged (диагностика freeze).
            stat.predict_compared = predict_compared;
            stat.pred_pos_miss = pred_loc_mismatch;
            stat.pred_dir_miss = pred_ori_mismatch;
            stat.pred_node_miss = pred_node_mismatch;
            stat.pred_manhattan_sum = pred_manhattan_sum;
            stat.pred_manhattan_max = pred_manhattan_max;
        }
    }

    // LORR_PREDICT_QUALITY=1 — агрегированная декомпозиция predict-mismatch по
    // компонентам (loc / ori / delay / mid / div) для локализации доминирующего
    // источника ошибки предсказания. Периодический stderr-вывод (в logs).
    {
        static const bool pq_enabled = []() {
            const char *p = std::getenv("LORR_PREDICT_QUALITY");
            return p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0');
        }();
        if (pq_enabled && g_step_async_warm) {
            static long acc_loc = 0, acc_ori = 0, acc_delay = 0, acc_mid = 0,
                        acc_div = 0, acc_n = 0, acc_b = 0;
            acc_loc += pred_loc_mismatch;
            acc_ori += pred_ori_mismatch;
            acc_delay += pred_in_delay;
            acc_mid += pred_in_mid_primitive;
            acc_div += divergence_count;
            acc_n += n;
            acc_b += 1;
            if (acc_b % 200 == 0 && acc_n > 0) {
                LOG(EXEC, DEBUG,
                    "[PRED] tick=", current_timestep, " boundaries=", acc_b,
                    " Navg=", acc_n / acc_b,
                    " loc=", 100.0 * acc_loc / acc_n, "% ori=", 100.0 * acc_ori / acc_n,
                    "% delay=", 100.0 * acc_delay / acc_n, "% mid=", 100.0 * acc_mid / acc_n,
                    "% div=", 100.0 * acc_div / acc_n, "%");
            }
        }
    }

    // Cooperative deadline (planning-55): на boundary план ПОНАДОБИЛСЯ → arm'им planner-дедлайн
    // = tick_start + (move_tl − margin − transfer) [=80ms], worker закругляется с лучшим планом.
    // Между boundary worker крутит свободно (disarmed); per-tick busy-wait (launch-блок ниже)
    // лишь ПЕЙСИТ тик до 90ms → worker набирает ~period × 90ms overlap → полный LNS. Executor ждёт
    // worker до exec_wait_deadline [=90ms] (на transfer позже planner'а — успеть забрать+записать
    // staged), НЕ дольше → не превышает move_tl → Simulator::move не штампует dead-тики.
    const bool coop_yield = step_coop_yield_enabled() && g_step_async_warm;
    const TimePoint exec_wait_deadline =
            t_step_tick_start + std::chrono::milliseconds(
                    std::max(1, exec_time_limit - step_coop_yield_margin_ms()));
    if (coop_yield) {
        straple::planner_solve_deadline().arm(t_step_tick_start + std::chrono::milliseconds(
                std::max(1, exec_time_limit - step_coop_yield_margin_ms()
                        - step_coop_yield_transfer_ms())));
    }

    // (1) Try get ready async result (non-blocking).
    const auto t_consume_start = std::chrono::steady_clock::now();
    std::vector<std::vector<straple::ActionType>> horizon;
    bool got_async = async_step_planner_singleton().poll(horizon);

    // (2) Если нет — дожидаемся worker'а. Coop: он обязан выйти к armed-дедлайну
    // [80ms] → ждём до exec_wait_deadline [90ms] и почти всегда получаем план;
    // блок ≤ move_tl − margin → dead-тиков нет. Легаси (coop=0): прежние
    // max(move_tl, period·action_time−5) ≈ 295ms (bench-эмпирика 2026-05-16:
    // fulfill-B 17070 vs no-wait 9811; ценой dead-тиков при overrun).
    if (!got_async && g_step_async_warm) {
        TimePoint wait_deadline;
        if (coop_yield) {
            wait_deadline = exec_wait_deadline;
        } else {
            const int action_cost = std::max(1, env->max_counter);
            const int action_time = std::max(1, env->action_time);
            wait_deadline = std::chrono::steady_clock::now() +
                    std::chrono::milliseconds(std::max(exec_time_limit,
                            step_boundary_period(action_cost) * action_time - 5));
        }
        got_async = async_step_planner_singleton().wait_until(horizon, wait_deadline);
    }
    if (coop_yield && got_async) {
        // План забран, worker idle → disarm: следующий job крутит свободно (оверлапит
        // inter-boundary тики под per-tick pace) до следующего boundary-harvest.
        // На miss дедлайн ОСТАВЛЯЕМ armed: worker обязан выйти как можно скорее
        // (иначе следующий launch блокировал бы main в ожидании слота); его stale
        // DONE-результат отбросит и disarm'ит launch следующего job'а.
        straple::planner_solve_deadline().disarm();
    }

    // STEP-stretch для фонового шедулера: даже если планер готов рано, executor ждёт
    // scheduler-worker до общего дедлайна (period·action_time), чтобы быстрый планер не
    // обрывал окно шедулера → свежее расписание к следующему boundary. Гейт
    // LORR_SCHEDULER_STEP_STRETCH + BACKGROUND scheduler mode.
    if (g_step_async_warm
            && straple::get_config().scheduler.step_stretch
            && straple::get_config().scheduler.mode == straple::SchedulerMode::BACKGROUND) {
        const int sched_budget_ms = std::max(exec_time_limit,
                straple::bridge::detail::step_stretch_budget_ms(env) - 5);
        const auto sched_deadline = t_consume_start +
                std::chrono::milliseconds(sched_budget_ms);
        straple::bridge::detail::async_scheduler_wait_ready(sched_deadline);
    }

    // Bounded scheduler-wait (LORR_SCHEDULER_WAIT_MS): executor ждёт scheduler-worker до
    // N мс ОТ ТЕКУЩЕГО МОМЕНТА (не полное окно, как step_stretch) — даёт фоновому шедулеру
    // доработать на свежем снапшоте, теряя максимум ~1 тик. Аналог planner-wait выше, но
    // для scheduler и с фиксированным лимитом. Ортогонален step_stretch/continuous.
    if (g_step_async_warm && straple::get_config().scheduler.scheduler_wait_ms > 0
            && straple::get_config().scheduler.mode == straple::SchedulerMode::BACKGROUND) {
        const auto sched_wait_deadline = std::chrono::steady_clock::now() +
                std::chrono::milliseconds(straple::get_config().scheduler.scheduler_wait_ms);
        straple::bridge::detail::async_scheduler_wait_ready(sched_wait_deadline);
    }

    bool used_cold_sync = false;
    long async_solve_ms = 0;
    if (got_async) {
        async_solve_ms = async_step_planner_singleton().last_solve_ms();
    }

    // (2.4) Zero-predict re-sync offset (LORR_EPIBTX_ZERO_PREDICT). Worker строил
    // horizon от РЕАЛЬНОГО launch-state S_L (snapshot в step_async_last_predicted),
    // не от predicted. За прошедшие period тиков агенты продвинулись по плану —
    // выдаём каждому ПРАВИЛЬНЫЙ остаток. Для каждого агента ищем offset = число
    // завершённых примитивов с launch: сравниваем «эффективную свободную позицию»
    // (actual, либо post-current-primitive если агент mid-primitive — его
    // staged.front() всё равно будет съеден ActionModel'ом при завершении примитива)
    // с траекторией horizon от S_L. offset найден → staged = horizon[offset..].
    // Не найден (план разошёлся) → divergent → staged=[] (W), ре-синхрон на след.
    // boundary. divergence_count перезаписываем настоящим числом divergent — это
    // кормит DIV-gate (LORR_STEP_SYNC_RESOLVE_DIV) корректным расхождением.
    const bool zero_predict_on = zero_predict_enabled() && g_step_async_warm;
    std::vector<int> zp_offset;        // horizon-offset на агента; -1 = divergent
    std::vector<char> zp_mid_at_apply; // агент mid-primitive в момент apply (front съест)
    if (zero_predict_on && got_async && static_cast<int>(horizon.size()) == n) {
        const auto &last_pred = step_async_last_predicted();
        const int cols = env->cols > 0 ? env->cols : 1;
        zp_offset.assign(static_cast<size_t>(n), -1);
        zp_mid_at_apply.assign(static_cast<size_t>(n), 0);
        int zp_divergent = 0;
        constexpr int kMaxOffsetSearch = 3;
        for (int i = 0; i < n; i++) {
            const size_t ui = static_cast<size_t>(i);
            if (ui >= last_pred.size() || ui >= env->system_states.size()) {
                continue;
            }
            const auto &sl = last_pred[ui];
            const auto &a = env->system_states[ui];
            if (sl.location < 0) {
                zp_offset[ui] = 0;  // нет launch-snapshot → план как есть
                continue;
            }
            const bool mid_actual = (a.counter.count > 0 &&
                                      a.counter.count < a.counter.maxCount &&
                                      a.current_action != Action::NA &&
                                      a.current_action != Action::W);
            zp_mid_at_apply[ui] = mid_actual ? 1 : 0;
            int eff_loc = a.location;
            int eff_ori = a.orientation;
            if (mid_actual) {
                if (a.current_action == Action::FW) {
                    eff_loc = predict_next_loc_helper(eff_loc, eff_ori, cols,
                            straple::ActionType::FORWARD);
                } else if (a.current_action == Action::CR) {
                    eff_ori = predict_next_ori_helper(eff_ori,
                            straple::ActionType::ROTATE);
                } else if (a.current_action == Action::CCR) {
                    eff_ori = predict_next_ori_helper(eff_ori,
                            straple::ActionType::COUNTER_ROTATE);
                }
            }
            int traj_loc = sl.location;
            int traj_ori = sl.orientation;
            const int horizon_len = static_cast<int>(horizon[ui].size());
            const int search_max = std::min(kMaxOffsetSearch, horizon_len);
            int matched = -1;
            for (int k = 0; k <= search_max; k++) {
                if (traj_loc == eff_loc && traj_ori == eff_ori) {
                    matched = k;
                    break;
                }
                if (k >= horizon_len) {
                    break;
                }
                const straple::ActionType act = horizon[ui][static_cast<size_t>(k)];
                traj_loc = predict_next_loc_helper(traj_loc, traj_ori, cols, act);
                traj_ori = predict_next_ori_helper(traj_ori, act);
            }
            if (matched < 0) {
                zp_divergent++;
            }
            zp_offset[ui] = matched;
        }
        divergence_count = zp_divergent;
    }

    // (2.5) Sync-resolve при высоком расхождении predicted↔actual
    // (LORR_STEP_SYNC_RESOLVE_DIV). Worker построил горизонт на predicted state;
    // если actual ушёл слишком далеко, применять его опасно (infeasible F →
    // reject → W, см. prediction-gap). Вместо apply пересчитываем план
    // СИНХРОННО на actual state тем же путём, что SYNC_STEP / cold-start.
    // Worker в этот момент IDLE (poll забрал DONE-результат) → нет конкуренции
    // за read-only singletons. Default (порог < 0) → блок не исполняется.
    bool used_sync_resolve = false;
    {
        const int sync_div_thr = step_sync_resolve_div_threshold();
        const int sync_rej_thr = step_sync_resolve_rej_threshold();
        bool should_resolve = false;
        if (got_async && g_step_async_warm && n > 0) {
            // Gate 3: small-map aggressive sync. На крошечных картах (free_cells <
            // порога) prediction структурно вредит, budget не нужен → resolve при
            // любом расхождении. free_cells считается один раз (карта константна).
            const int smallmap_thr = step_sync_smallmap_threshold();
            if (smallmap_thr >= 0 && divergence_count > 0) {
                static int free_cells_cached = -1;
                if (free_cells_cached < 0) {
                    long fc = 0;
                    for (const auto cell : env->map) {
                        if (cell == 0) fc++;
                    }
                    free_cells_cached = static_cast<int>(fc);
                    LOG(EXEC, DEBUG,
                        "[STEP_SMALLMAP] n=", n, " free_cells=", free_cells_cached);
                }
                if (free_cells_cached < smallmap_thr) {
                    should_resolve = true;
                }
            }
            // Gate 1: position-divergence fraction (predicted↔actual).
            if (!should_resolve && sync_div_thr >= 0 &&
                    divergence_count * 100 > sync_div_thr * n) {
                should_resolve = true;
            }
            // Gate 2: plan-infeasibility (reject) fraction. У скольких свободных
            // агентов первое действие worker-горизонта ActionModel отверг бы на
            // actual state. Меряет «плох ли план», а не «сдвинулись ли позиции».
            if (!should_resolve && sync_rej_thr >= 0 &&
                    static_cast<int>(horizon.size()) == n) {
                std::vector<Action> intended(static_cast<size_t>(n), Action::W);
                for (int i = 0; i < n; i++) {
                    const size_t ui = static_cast<size_t>(i);
                    if (ui >= env->system_states.size()) continue;
                    if (env->system_states[ui].delay.inDelay) continue;
                    if (!horizon[ui].empty()) {
                        intended[ui] = straple::bridge::detail::straple_action_type_to_lorr(
                                horizon[ui][0]);
                    }
                }
                std::vector<char> rej_chose;
                straple::priority_tpg_executor::predict_resolve_external(
                        env, env->system_states, intended, rej_chose);
                int reject_count = 0;
                for (int i = 0; i < n; i++) {
                    const size_t ui = static_cast<size_t>(i);
                    if (intended[ui] != Action::W &&
                            !rej_chose.empty() && !rej_chose[ui]) {
                        reject_count++;
                    }
                }
                if (reject_count * 100 > sync_rej_thr * n) {
                    should_resolve = true;
                }
            }
        }
        if (should_resolve) {
            next_command_micro_planner(exe, exec_time_limit, agent_command,
                                       straple::get_config().planner.type);
            used_sync_resolve = true;
        }
    }

    // LEAD_STEP mid-period: worker промахнулся мимо consume-дедлайна (got_async=false
    // после warm) → sync-fallback в else-ветке ниже вместо stale staged (иначе
    // congestion spiral → метастабильный gridlock). См. step_lead_sync_fallback_enabled.
    const bool lead_midperiod_sync_fallback = [&]() -> bool {
        if (got_async || !g_step_async_warm) {
            return false;
        }
        if (!step_lead_sync_fallback_enabled()
                || straple::get_config().planner.mode != straple::PlannerMode::LEAD_STEP) {
            return false;
        }
        const int lead_ac = std::max(1, env->max_counter);
        const int lead_now = step_lead_ticks(lead_ac);
        return lead_now > 0 && lead_now < step_boundary_period(lead_ac);
    }();

    // (3) Запись horizon в Simulator::staged_actions через side-channel.
    if (!used_sync_resolve && got_async && static_cast<int>(horizon.size()) == n &&
            g_simulator_staged_ptr != nullptr) {
        namespace bridge = straple::bridge::detail;
        auto &sim_staged = *g_simulator_staged_ptr;
        if (static_cast<int>(sim_staged.size()) < n) {
            sim_staged.resize(static_cast<size_t>(n));
        }
        // Re-validation (LORR_ASYNC_STEP_RESYNC=1): worker строил план
        // на predicted T state, но actual может расходиться (delay, ActionModel
        // rejection, head_conflict_guard rewrite). Применять horizon для
        // расходящегося агента опасно — план рассчитан для несуществующей
        // позиции/ориентации, может дать head-on или wall collision.
        // Для divergent агентов patch staged = [] → Simulator выдаст W;
        // следующий boundary worker получит свежий actual state и строит
        // правильный план.
        const bool resync_on = async_step_resync_enabled() && g_step_async_warm;
        const auto &last_pred = step_async_last_predicted();
        int resync_patched = 0;
        // Worker считал на predicted T state (snapshot где он будет ПОСЛЕ
        // applied предыдущего primitive). horizon[0] = первое действие
        // starting from этой позиции. Apply staged = horizon[0..end].
        for (int i = 0; i < n; i++) {
            const size_t ui = static_cast<size_t>(i);
            // Zero-predict путь: пишем horizon[offset..] по re-sync offset'у (2.4).
            if (zero_predict_on) {
                const int off = (ui < zp_offset.size()) ? zp_offset[ui] : -1;
                if (off < 0) {
                    // divergent (план разошёлся с фактом) → НЕ трогаем staged: агент
                    // продолжает СВОЙ старый когерентный план (остаток horizon с
                    // прошлого boundary, минус потреблённый примитив) вместо W-стойки.
                    // W-шторм divergent-агентов был главной потерей на dense (iter7:
                    // −38%). Ре-синхрон на следующем boundary.
                    resync_patched++;
                    continue;
                }
                sim_staged[ui].clear();
                // mid-primitive агент: текущий примитив доиграется (ActionModel
                // continue), и на его завершении Simulator съест ОДИН staged-элемент
                // (правило erase «agent moved»). Ставим НЕ-W филлер (= текущий
                // primitive action) placeholder'ом этого примитива — он съедается на
                // завершении, horizon[off] сохраняется. W-филлер НЕЛЬЗЯ: на
                // mid-primitive W замораживает примитив (result_state action==W →
                // pause + erase W), и horizon[off] всё равно был бы съеден (skip).
                // Значение филлера не влияет на исполнение (executed_action форсится
                // в prev.current_action), важно лишь != W.
                if (ui < zp_mid_at_apply.size() && zp_mid_at_apply[ui] &&
                        ui < env->system_states.size()) {
                    const Action cur = env->system_states[ui].current_action;
                    sim_staged[ui].push_back(
                            (cur == Action::NA || cur == Action::W) ? Action::FW : cur);
                }
                for (size_t j = static_cast<size_t>(off); j < horizon[ui].size(); j++) {
                    sim_staged[ui].push_back(bridge::straple_action_type_to_lorr(horizon[ui][j]));
                }
                continue;
            }
            sim_staged[ui].clear();
            bool divergent = false;
            if (resync_on && ui < last_pred.size() && ui < env->system_states.size()) {
                const auto &p = last_pred[ui];
                const auto &a = env->system_states[ui];
                if (p.location >= 0) {
                    const bool mid_actual = (a.counter.count > 0 &&
                                              a.counter.count < a.counter.maxCount &&
                                              a.current_action != Action::NA &&
                                              a.current_action != Action::W);
                    const bool mid_pred = (p.counter_count > 0 &&
                                            p.current_action != Action::NA &&
                                            p.current_action != Action::W);
                    if (a.location != p.location ||
                            a.orientation != p.orientation ||
                            mid_actual != mid_pred) {
                        divergent = true;
                    }
                }
            }
            if (divergent) {
                resync_patched++;
                continue;
            }
            for (size_t j = 0; j < horizon[ui].size(); j++) {
                sim_staged[ui].push_back(bridge::straple_action_type_to_lorr(horizon[ui][j]));
            }
        }
        (void)resync_patched;

        // HOLD (LORR_STEP_PRED_FALLBACK_HOLD): для свободных агентов, чьё первое
        // действие ActionModel отверг бы на actual state, пишем W в front()
        // (хвост горизонта сохраняется). Альтернатива RESYNC'у (тот empty-drop'ит
        // весь горизонт) — взаимоисключающа с ним. Default OFF.
        if (step_pred_fallback_hold_enabled() && g_step_async_warm && !resync_on &&
                !zero_predict_on) {
            std::vector<Action> intended(static_cast<size_t>(n), Action::W);
            for (int i = 0; i < n; i++) {
                const size_t ui = static_cast<size_t>(i);
                if (ui >= env->system_states.size()) continue;
                if (env->system_states[ui].delay.inDelay) continue;
                if (ui < sim_staged.size() && !sim_staged[ui].empty()) {
                    intended[ui] = sim_staged[ui].front();
                }
            }
            std::vector<char> hold_chose;
            straple::priority_tpg_executor::predict_resolve_external(
                    env, env->system_states, intended, hold_chose);
            for (int i = 0; i < n; i++) {
                const size_t ui = static_cast<size_t>(i);
                if (ui >= env->system_states.size()) continue;
                const auto &st = env->system_states[ui];
                if (st.counter.count != 0 || st.delay.inDelay) continue;
                if (intended[ui] == Action::W) continue;
                if (!hold_chose.empty() && !hold_chose[ui] &&
                        ui < sim_staged.size() && !sim_staged[ui].empty()) {
                    sim_staged[ui].front() = Action::W;
                }
            }
        }
    } else if (!g_step_async_warm) {
        // Cold start — async ещё ни разу не выдавал результат. Используем
        // синхронный путь (как в старой версии) ОДИН раз, чтобы заполнить
        // staged. Дальше pipeline уйдёт в чистый async через
        // launch_async_step_solve_after_guard.
        next_command_micro_planner(exe, exec_time_limit, agent_command,
                                   straple::get_config().planner.type);
        used_cold_sync = true;
    } else if (lead_midperiod_sync_fallback) {
        // LEAD_STEP mid-period, worker промахнулся после warm-up → синхронный solve на
        // ACTUAL (как cold-start) вместо stale/W staged. Разрывает congestion spiral:
        // флот всегда получает валидный план → graceful degrade к SYNC на промахах,
        // hit-boundary'и остаются async. Без этого — метастабильный gridlock (0).
        // Miss оставил planner-дедлайн armed (см. harvest) — синхронный solve на main
        // им останавливаться не должен → disarm; отставший worker дожмёт force-arm
        // в launch() следующего job'а.
        if (coop_yield) {
            straple::planner_solve_deadline().disarm();
        }
        next_command_micro_planner(exe, exec_time_limit, agent_command,
                                   straple::get_config().planner.type);
        used_cold_sync = true;
    }
    // else: got_async=false и pipeline уже warm (STEP/SYNC) — оставляем stale staged
    // (Simulator продолжит по предыдущему horizon, head_conflict_guard
    // продолжает работать).

    g_step_async_warm = true;

    // (4) agent_command = GO для всех (Simulator консумит staged.front()).
    for (int i = 0; i < n; i++) {
        agent_command[i] = ExecutionCommand::GO;
    }

    const auto t_consume_end = std::chrono::steady_clock::now();
    const long sync_consume_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            t_consume_end - t_consume_start).count();

    // === Heartbeat STEP-worker'а (см. step_worker_heartbeat).
    {
        const int move_tl = std::max(1, exec_time_limit);  // = move_time_limit
        auto &ctrl = step_worker_heartbeat();

        // Оценка induced dead ticks по sync_consume (нижняя граница: реальный
        // next_command включает ещё guard + launch predict, см. Simulator::move).
        long dead_est = 0;
        if (sync_consume_ms > move_tl) {
            dead_est = (sync_consume_ms - 1) / move_tl;
        }

        // Heartbeat: периодический stderr-вывод (попадает в logs/runs/*.log).
        if (step_planner_log_enabled()) {
            ctrl.boundaries++;
            if (got_async) {
                ctrl.got_async_count++;
            } else {
                ctrl.stale_count++;
            }
            if (used_cold_sync) {
                ctrl.cold_sync_count++;
            }
            ctrl.dead_ticks_est += dead_est;
            if (async_solve_ms > 0) {
                ctrl.worker_ms_sum += static_cast<double>(async_solve_ms);
            }
            if (async_solve_ms > ctrl.worker_ms_max) {
                ctrl.worker_ms_max = async_solve_ms;
            }
            ctrl.sync_consume_ms_sum += static_cast<double>(sync_consume_ms);
            if (sync_consume_ms > ctrl.sync_consume_ms_max) {
                ctrl.sync_consume_ms_max = sync_consume_ms;
            }
            const long long since = ctrl.boundaries - ctrl.last_log_boundary;
            if (since >= step_planner_log_period()) {
                const double inv = since > 0 ? 1.0 / static_cast<double>(since) : 0.0;
                LOG(EXEC, DEBUG,
                    "[STEP_LNS] tick=", current_timestep, " boundaries=", ctrl.boundaries,
                    " got_async=", static_cast<double>(ctrl.got_async_count) * inv,
                    " stale=", static_cast<double>(ctrl.stale_count) * inv,
                    " cold=", ctrl.cold_sync_count,
                    " worker_ms(avg/max)=", ctrl.worker_ms_sum * inv, "/", ctrl.worker_ms_max,
                    " block_ms(avg/max)=", ctrl.sync_consume_ms_sum * inv, "/", ctrl.sync_consume_ms_max,
                    " dead_ticks~=", ctrl.dead_ticks_est,
                    " window_ms=", ctrl.last_launch_window_ms);
                ctrl.last_log_boundary = ctrl.boundaries;
                ctrl.got_async_count = 0;
                ctrl.stale_count = 0;
                ctrl.dead_ticks_est = 0;
                ctrl.worker_ms_sum = 0.0;
                ctrl.worker_ms_max = 0;
                ctrl.sync_consume_ms_sum = 0.0;
                ctrl.sync_consume_ms_max = 0;
            }
        }
    }

    const auto &sim_staged_ref = (g_simulator_staged_ptr != nullptr)
            ? *g_simulator_staged_ptr : env->staged_actions;
    emit_step_planner_event_if_enabled(env, async_solve_ms, sync_consume_ms,
            got_async, used_cold_sync, sim_staged_ref,
            boundary_calls_in_run, total_calls_in_run, non_boundary_calls_in_run);

    // === Trace: write NDJSON event для текущей boundary.
    stat.async_solve_wall_ms = async_solve_ms;
    stat.sync_consume_ms = sync_consume_ms;
    stat.got_async = got_async;
    stat.used_cold_sync = used_cold_sync;
    stat.horizon_size_n = static_cast<int>(horizon.size());

    // === Trace: simulate ActionModel resolution → cколько F было бы reject'нуто.
    int will_be_rejected = 0;
    int will_F = 0;
    if (FILE *fp = step_trace_file()) {
        std::vector<Action> intended(n, Action::W);
        for (int i = 0; i < n; i++) {
            const size_t ui = static_cast<size_t>(i);
            if (ui < env->system_states.size() && env->system_states[ui].delay.inDelay) {
                intended[i] = Action::W;
                continue;
            }
            if (ui < sim_staged_ref.size() && !sim_staged_ref[ui].empty()) {
                intended[i] = sim_staged_ref[ui].front();
            }
        }
        std::vector<char> chose;
        straple::priority_tpg_executor::predict_resolve_external(
                env, env->system_states, intended, chose);
        for (int i = 0; i < n; i++) {
            if (intended[i] == Action::FW) will_F++;
            if (intended[i] != Action::W && !chose.empty() && !chose[i]) will_be_rejected++;
        }
        stat.rejects_at_this_tick = will_be_rejected;

        std::fprintf(fp,
                "{\"ev\":\"boundary\",\"tick\":%d,\"boundary_idx\":%d,\"action_cost\":%d,\"n\":%d,"
                "\"got_async\":%d,\"used_cold_sync\":%d,"
                "\"async_solve_wall_ms\":%ld,\"sync_consume_ms\":%ld,"
                "\"predict_states_ms\":%ld,\"fill_robots_ms\":%ld,"
                "\"after_guard_total_ms\":%ld,"
                "\"horizon_n\":%d,"
                "\"pred_loc_mismatch\":%d,\"pred_ori_mismatch\":%d,"
                "\"pred_in_delay\":%d,\"pred_in_mid_primitive\":%d,"
                "\"will_F\":%d,\"will_be_rejected\":%d}\n",
                current_timestep, boundary_calls_in_run, action_cost, n,
                got_async ? 1 : 0, used_cold_sync ? 1 : 0,
                stat.async_solve_wall_ms, stat.sync_consume_ms,
                stat.predict_states_ms, stat.fill_robots_ms,
                stat.total_after_guard_ms,
                stat.horizon_size_n,
                pred_loc_mismatch, pred_ori_mismatch,
                pred_in_delay, pred_in_mid_primitive,
                will_F, will_be_rejected);

        if (step_trace_per_agent() && g_step_async_warm) {
            auto &last_pred = step_async_last_predicted();
            const int agents_to_log = std::min(n, 64);  // top-N для управления размером
            int logged = 0;
            for (int i = 0; i < n && logged < agents_to_log; i++) {
                const size_t ui = static_cast<size_t>(i);
                if (ui >= env->system_states.size() || ui >= last_pred.size()) continue;
                const auto &actual = env->system_states[ui];
                const auto &pred = last_pred[ui];
                if (pred.location < 0) continue;
                const bool loc_mm = (actual.location != pred.location);
                const bool ori_mm = (actual.orientation != pred.orientation);
                if (!loc_mm && !ori_mm && !actual.delay.inDelay && actual.counter.count == 0) continue;
                std::fprintf(fp,
                        "{\"ev\":\"agent\",\"tick\":%d,\"a\":%d,"
                        "\"actual_loc\":%d,\"actual_ori\":%d,\"actual_cnt\":%d,\"actual_cur\":%d,"
                        "\"actual_in_delay\":%d,"
                        "\"pred_loc\":%d,\"pred_ori\":%d,"
                        "\"loc_mismatch\":%d,\"ori_mismatch\":%d}\n",
                        current_timestep, i,
                        actual.location, actual.orientation,
                        actual.counter.count, static_cast<int>(actual.current_action),
                        actual.delay.inDelay ? 1 : 0,
                        pred.location, pred.orientation,
                        loc_mm ? 1 : 0, ori_mm ? 1 : 0);
                logged++;
            }
        }
        std::fflush(fp);
    }

    (void)exec_time_limit;
    (void)action_cost;
    (void)will_F;
    (void)will_be_rejected;
}

} // namespace

// World::predict (задача 59, Phase-4 substrate). БЕЗ SharedEnvironment:
// карта — straple::get_map().lorr01(), guard/оракул — env-независимые ядра.
// Определение ЗДЕСЬ, а не в world.cpp: физика шага — TU-локальный единый per-tick
// блок predict_advance_one_tick (+ delay-политика predict_smart_delay_left) — в
// хедеры не экспортирована, а дублировать её в bridge-TU нельзя (один источник
// истины; имена анонимного неймспейса видны unqualified в этом TU). Шагает ВЕСЬ
// мир тик за тиком: физика Agent'ов — реплей Simulator-семантики через SoA-scratch
// (маршал swap'ами, O(1) на staged, без копий); delay_age — ++/сброс по
// предсказанному inDelay; задача агента (tasks[task_index]) — реплей
// waypoint-предиката TaskManager по предсказанной позиции (один if, ≤1
// waypoint/тик); validate() — на входе и после каждого тика (config world.validate).
namespace straple::bridge::detail {

void World::predict(int ticks) {
    const int agent_count = static_cast<int>(agents.size());
    if (agent_count <= 0 || ticks <= 0) {
        return;  // пустой снимок (world.full_state OFF) / нулевая глубина — no-op
    }
    const Map &world_map = get_map();
    const int rows = static_cast<int>(world_map.get_rows());
    const int cols = static_cast<int>(world_map.get_cols());
    const std::vector<int> &grid_map = world_map.lorr01();
    if (rows <= 0 || cols <= 0
            || static_cast<int>(grid_map.size()) != rows * cols) {
        return;  // карта не инициализирована (до init_from_shared_env) — no-op
    }

    const auto &world_cfg = straple::get_config().world;
    const config::PredictDelayModel delay_model = world_cfg.predict_delay;
    // Эффективная заморозка delayed: внешний запрос (freeze_delayed, LEAD_STEP
    // mid-period) ИЛИ любая delay-модель кроме PESSIMISTIC (конечный W-prefix —
    // физически верная пауза примитива). PESSIMISTIC без внешнего запроса НЕ
    // морозит: mid-primitive delayed доигрывает примитив (STEP-флагман #75/#77;
    // безусловная заморозка на eval #78 = −0.177).
    const bool freeze = freeze_delayed
            || delay_model != config::PredictDelayModel::PESSIMISTIC;

    static thread_local std::vector<::State> scratch_states;
    static thread_local std::vector<std::vector<::Action>> scratch_staged;
    static thread_local std::vector<int> scratch_delay_left;
    static thread_local std::vector<::Action> requested;
    static thread_local std::vector<char> chose;
    static thread_local std::vector<ExecutionCommand> agent_command;

    scratch_states.resize(static_cast<size_t>(agent_count));
    scratch_staged.resize(static_cast<size_t>(agent_count));
    scratch_delay_left.resize(static_cast<size_t>(agent_count));
    agent_command.resize(static_cast<size_t>(agent_count));

    // Валидация ВХОДА (снимок, от которого предсказываем): ломаный вход — ломаное
    // предсказание независимо от корректности шага (напр. реальный head-on-F
    // deadlock в снимке). Дальше — после каждого предсказанного тика.
    if (world_cfg.validate) {
        (void)validate();
    }

    // ⚠ thread_local-scratch'и в лямбды НЕ захватываются (на pool-потоке имя
    // резолвится в ЕГО пустой экземпляр → OOB) — локальные ссылки вызывающего.
    std::vector<::State> &states_scratch = scratch_states;
    std::vector<std::vector<::Action>> &staged_scratch = scratch_staged;
    std::vector<int> &delay_scratch = scratch_delay_left;
    std::vector<ExecutionCommand> &command_scratch = agent_command;
    for (int step = 0; step < ticks; step++) {
        // Unpack per-agent независим (свой слот world_agent/scratch, lazy
        // delay_left — чистая функция бракета+age) → параллелится байт-в-байт.
        straple::parallel_for_agents(static_cast<size_t>(agent_count),
                                     [&](size_t begin, size_t end) {
        for (size_t agent_index = begin; agent_index < end; agent_index++) {
            Agent &world_agent = agents[agent_index];
            ::State &scratch_state = states_scratch[agent_index];
            scratch_state.location = world_agent.location;
            scratch_state.timestep = tick;
            scratch_state.orientation = world_agent.orientation;
            scratch_state.counter.count = world_agent.counter_count;
            scratch_state.counter.maxCount = action_cost;
            scratch_state.delay.inDelay = world_agent.in_delay;
            scratch_state.delay.minDelay = delay_min;
            scratch_state.delay.maxDelay = delay_max;
            scratch_state.current_action = world_agent.current_action;
            if (world_agent.delay_left < 0) {
                // Ленивая инициализация W-prefix остатка delay по стратегии
                // world.predict_delay (бракет delay_min/max + age).
                world_agent.delay_left = 0;
                if (world_agent.in_delay) {
                    if (delay_model == config::PredictDelayModel::PESSIMISTIC) {
                        world_agent.delay_left = action_cost + 1;
                    } else if (delay_model == config::PredictDelayModel::OPTIMISTIC) {
                        world_agent.delay_left = 0;
                    } else {
                        world_agent.delay_left = predict_smart_delay_left(
                                delay_min, delay_max, world_agent.delay_age);
                    }
                    if (world_agent.delay_left == 0) {
                        // Нулевой префикс (OPTIMISTIC / SMART на age==hi): агент
                        // возобновляется СРАЗУ — гасим inDelay здесь, т.к. путь
                        // «декремент до 0 → снять флаг» при delay_left=0 не
                        // исполняется; иначе стейл-флаг утекал в roll →
                        // fill_robots_from_roll W-префиксил «разбуженного»
                        // агента, а delay_age рос вечно.
                        world_agent.in_delay = false;
                        scratch_state.delay.inDelay = false;
                    }
                }
            }
            std::swap(staged_scratch[agent_index], world_agent.staged);
            delay_scratch[agent_index] = world_agent.delay_left;
            command_scratch[agent_index] = world_agent.stop
                    ? ExecutionCommand::STOP
                    : ExecutionCommand::GO;
        }
        });
        requested.assign(static_cast<size_t>(agent_count), Action::W);
        chose.clear();

        predict_advance_one_tick(agent_count, rows, cols, grid_map,
                                 scratch_states, scratch_staged, scratch_delay_left,
                                 agent_command, world_cfg.predict_guard, freeze,
                                 requested, chose, world_cfg.predict_stale_flush);

        // Pack per-agent независим (свой слот; task_index↔agent — связка 1:1,
        // см. validate «симметрия связки») → параллелится байт-в-байт.
        straple::parallel_for_agents(static_cast<size_t>(agent_count),
                                     [&](size_t begin, size_t end) {
        for (size_t agent_index = begin; agent_index < end; agent_index++) {
            Agent &world_agent = agents[agent_index];
            const ::State &scratch_state = states_scratch[agent_index];
            world_agent.location = scratch_state.location;
            world_agent.orientation = scratch_state.orientation;
            world_agent.current_action = scratch_state.current_action;
            world_agent.counter_count = scratch_state.counter.count;
            world_agent.in_delay = scratch_state.delay.inDelay;
            std::swap(world_agent.staged, staged_scratch[agent_index]);
            world_agent.delay_left = delay_scratch[agent_index];
            world_agent.delay_age = world_agent.in_delay
                    ? world_agent.delay_age + 1
                    : 0;
            if (world_agent.task_index >= 0
                    && world_agent.task_index < static_cast<int>(tasks.size())) {
                Task &world_task = tasks[static_cast<size_t>(world_agent.task_index)];
                if (!world_task.done
                        && world_task.crossed_idx
                                   < static_cast<int>(world_task.locations.size())
                        && world_agent.location
                                   == world_task.locations[static_cast<size_t>(
                                           world_task.crossed_idx)]) {
                    world_task.crossed_idx++;
                    world_task.hard_committed = world_task.crossed_idx >= 1;
                    world_task.done = world_task.crossed_idx
                            >= static_cast<int>(world_task.locations.size());
                }
            }
        }
        });
        tick++;

        if (world_cfg.validate) {
            (void)validate();
        }
    }
}

// Валидатор мира (декларация в world.hpp). Клеточная уникальность + целочисленная
// реплика box-геометрии ActionModel: единственный источник box-пересечений при
// уникальных клетках — mid-FW проникновение в СОСЕДНЮЮ занятую клетку (глубина =
// counter_count/action_cost), поэтому float-боксы не нужны: паровозик в одну
// сторону валиден при counter въезжающего ≤ counter освобождающего, всё остальное
// (стоящий/вращающийся/перпендикулярный/встречный блокер) — пересечение при любом
// проникновении. Head-conflict предикаты: два mid-FW в одну целевую клетку и
// взаимный swap — предвестники permanent deadlock (см. head_on_f_deadlock.hpp).
// Нарушение → capped WARN-лог (общий бюджет на процесс) + false.
bool World::validate() const {
    const int agent_count = static_cast<int>(agents.size());
    if (agent_count <= 0) {
        return true;
    }
    const Map &world_map = get_map();
    const int rows = static_cast<int>(world_map.get_rows());
    const int cols = static_cast<int>(world_map.get_cols());
    const std::vector<int> &grid_map = world_map.lorr01();
    if (rows <= 0 || cols <= 0
            || static_cast<int>(grid_map.size()) != rows * cols) {
        return true;  // карта не инициализирована — валидировать нечем
    }
    const int cell_count = rows * cols;
    const int duration = std::max(1, action_cost);

    static std::atomic<int> warn_budget{20};
    const auto report = [this](int agent, int other, const char *what) -> bool {
        if (warn_budget.fetch_sub(1, std::memory_order_relaxed) > 0) {
            LOG(EXEC, WARN, "[World::validate] tick=", tick, " agents=(", agent,
                ",", other, ") ", what);
        }
        return false;
    };
    const auto mid_forward = [duration](const Agent &a) -> bool {
        return a.current_action == ::Action::FW
                && a.counter_count > 0 && a.counter_count < duration;
    };

    // Flat epoch-владельцы вместо unordered_map (валидация зовётся на КАЖДЫЙ
    // predicted-тик — hash-аллокации были заметной частью predict-стоимости на
    // 10k-агентных картах). Семантика emplace/find сохранена байт-в-байт.
    static thread_local std::vector<uint32_t> cell_owner_epoch;
    static thread_local std::vector<int> cell_owner_agent;
    static thread_local std::vector<uint32_t> forward_owner_epoch;
    static thread_local std::vector<int> forward_owner_agent;
    static thread_local uint32_t validate_epoch = 0;
    if (static_cast<int>(cell_owner_epoch.size()) < cell_count) {
        cell_owner_epoch.assign(static_cast<size_t>(cell_count), 0u);
        cell_owner_agent.resize(static_cast<size_t>(cell_count));
        forward_owner_epoch.assign(static_cast<size_t>(cell_count), 0u);
        forward_owner_agent.resize(static_cast<size_t>(cell_count));
        validate_epoch = 0;
    }
    validate_epoch++;
    if (validate_epoch == 0) {
        std::fill(cell_owner_epoch.begin(), cell_owner_epoch.end(), 0u);
        std::fill(forward_owner_epoch.begin(), forward_owner_epoch.end(), 0u);
        validate_epoch = 1;
    }
    for (int agent = 0; agent < agent_count; agent++) {
        const Agent &world_agent = agents[static_cast<size_t>(agent)];
        if (world_agent.location < 0 || world_agent.location >= cell_count) {
            return report(agent, -1, "location вне карты");
        }
        if (grid_map[static_cast<size_t>(world_agent.location)] != 0) {
            return report(agent, -1, "агент на препятствии");
        }
        if (world_agent.orientation < 0 || world_agent.orientation >= 4) {
            return report(agent, -1, "невалидная ориентация");
        }
        if (world_agent.counter_count < 0 || world_agent.counter_count >= duration) {
            return report(agent, -1, "counter вне [0, action_cost)");
        }
        const size_t location_index = static_cast<size_t>(world_agent.location);
        if (cell_owner_epoch[location_index] == validate_epoch) {
            return report(agent, cell_owner_agent[location_index],
                          "два агента в одной клетке");
        }
        cell_owner_epoch[location_index] = validate_epoch;
        cell_owner_agent[location_index] = agent;
    }

    for (int agent = 0; agent < agent_count; agent++) {
        const Agent &world_agent = agents[static_cast<size_t>(agent)];
        if (!mid_forward(world_agent)) {
            continue;
        }
        const int dest = forward_dest_cell(world_agent.location,
                                           world_agent.orientation, rows, cols);
        if (dest < 0 || dest >= cell_count
                || grid_map[static_cast<size_t>(dest)] != 0) {
            return report(agent, -1, "mid-FW в стену / за карту");
        }
        const size_t dest_index = static_cast<size_t>(dest);
        if (forward_owner_epoch[dest_index] == validate_epoch) {
            return report(agent, forward_owner_agent[dest_index],
                          "head conflict: два mid-FW в одну целевую клетку");
        }
        forward_owner_epoch[dest_index] = validate_epoch;
        forward_owner_agent[dest_index] = agent;
        if (cell_owner_epoch[dest_index] != validate_epoch) {
            continue;
        }
        const int blocker_agent = cell_owner_agent[dest_index];
        const Agent &blocker = agents[static_cast<size_t>(blocker_agent)];
        if (mid_forward(blocker)
                && blocker.orientation == world_agent.orientation) {
            if (world_agent.counter_count > blocker.counter_count) {
                return report(agent, blocker_agent,
                              "box overlap: въезд глубже, чем блокер освободил");
            }
            continue;  // паровозик в одну сторону, фазы согласованы
        }
        if (mid_forward(blocker)
                && forward_dest_cell(blocker.location, blocker.orientation,
                                     rows, cols) == world_agent.location) {
            return report(agent, blocker_agent,
                          "head-on swap: взаимные mid-FW друг в друга");
        }
        return report(agent, blocker_agent,
                      "box overlap: mid-FW в занятую клетку");
    }

    // Задачи (заполнены только у full-state капчера; предикторные миры держат
    // tasks пустыми → секция бесплатна). Инварианты пула + СИММЕТРИЯ связки
    // агент↔задача с обеих сторон.
    const int task_count = static_cast<int>(tasks.size());
    for (int task_idx = 0; task_idx < task_count; task_idx++) {
        const Task &world_task = tasks[static_cast<size_t>(task_idx)];
        if (task_idx > 0
                && tasks[static_cast<size_t>(task_idx - 1)].task_id
                           >= world_task.task_id) {
            return report(task_idx, -1, "tasks не строго отсортированы по task_id");
        }
        const int waypoint_count = static_cast<int>(world_task.locations.size());
        if (waypoint_count == 0) {
            return report(task_idx, -1, "задача без waypoint'ов");
        }
        for (const int waypoint : world_task.locations) {
            if (waypoint < 0 || waypoint >= cell_count
                    || grid_map[static_cast<size_t>(waypoint)] != 0) {
                return report(task_idx, -1, "waypoint вне карты / на препятствии");
            }
        }
        if (world_task.crossed_idx < 0 || world_task.crossed_idx > waypoint_count) {
            return report(task_idx, -1, "crossed_idx вне [0, waypoints]");
        }
        if (world_task.hard_committed != (world_task.crossed_idx >= 1)) {
            return report(task_idx, -1, "hard_committed не согласован с crossed_idx");
        }
        if (world_task.done != (world_task.crossed_idx >= waypoint_count)) {
            return report(task_idx, -1, "done не согласован с crossed_idx");
        }
        if (world_task.agent_id >= 0) {
            if (world_task.agent_id >= agent_count) {
                return report(task_idx, world_task.agent_id, "agent_id задачи вне флота");
            }
            const Agent &owner = agents[static_cast<size_t>(world_task.agent_id)];
            if (owner.task_index != task_idx) {
                return report(task_idx, world_task.agent_id,
                              "агент не ссылается обратно на свою задачу");
            }
            if (owner.task_id != world_task.task_id) {
                return report(task_idx, world_task.agent_id,
                              "task_id связки агент↔задача расходится");
            }
        }
    }
    for (int agent = 0; agent < agent_count; agent++) {
        const Agent &world_agent = agents[static_cast<size_t>(agent)];
        if (world_agent.task_index < 0) {
            if (task_count > 0 && world_agent.task_id >= 0) {
                return report(agent, -1, "task_id без task_index");
            }
            continue;
        }
        if (world_agent.task_index >= task_count) {
            return report(agent, -1, "task_index вне пула задач");
        }
        const Task &bound_task = tasks[static_cast<size_t>(world_agent.task_index)];
        if (bound_task.agent_id != agent) {
            return report(agent, bound_task.agent_id,
                          "задача агента принадлежит другому агенту");
        }
        if (bound_task.task_id != world_agent.task_id) {
            return report(agent, -1, "task_id агента расходится с задачей");
        }
    }
    return true;
}

} // namespace straple::bridge::detail


namespace straple {
namespace exec {

// DefaultExecutor — ExecBackend::DEFAULT-ветка всех четырёх методов: starter-kit
// поведение через DefaultPlanner::execute_* (+ exec_trace в initialize, +
// counter/delay reset и trace в process_new_plan). mcp под DEFAULT — логическая
// ошибка (starter-kit зовёт свободный DefaultPlanner::mcp, не этот метод), потому
// FAILED_ASSERT. Аналог DefaultScheduler в scheduler/scheduler_dispatch.cpp.
class DefaultExecutor final : public Executor {
public:
    explicit DefaultExecutor(uint32_t threads) : Executor(threads) {}

private:
    void initialize(::Executor *host, int preprocess_time_limit) override {
        DefaultPlanner::execute_initialize(preprocess_time_limit, host->env);
        if (straple::exec_trace::enabled() && host->env != nullptr) {
            const int derived_window = host->env->min_planner_communication_time /
                    std::max(1, host->env->action_time * host->env->max_counter) + 1;
            straple::exec_trace::log_init("DEFAULT", host->env->num_of_agents,
                    host->env->rows, host->env->cols, host->env->max_counter, host->env->action_time,
                    host->env->min_planner_communication_time,
                    host->window_size > 0 ? host->window_size : derived_window);
        }
    }

    std::vector<State> process_new_plan(::Executor *host, int sync_time_limit,
            Plan &plan_struct, std::vector<std::vector<Action>> &staged_actions) override {
        // default_planner/default_executor.cpp находится в unmodifiable-списке
        // (Evaluation_Environment.md): тест-система перезаписывает его на
        // upstream-версию, в которой execute_process_new_plan ОСТАВЛЯЕТ в
        // predicted_states "сырые" counter/current_action/delay из system_states.
        // Эти значения уезжают в env->curr_states для следующего планирования —
        // и вызывают зависание/коллизии (на warehouse fulfill: ActionModel
        // throws "Sanity check failed after dependency resolution: agent X
        // overlaps agent Y" → процесс падает с ненулевым exit code, evaluation
        // обрывается на первой тяжёлой карте). Локальный bugfix в default_executor.cpp
        // (commit 1898ba1) тестом откатывается, поэтому делаем эквивалентный сброс
        // здесь — в модифицируемом файле.
        auto predicted = DefaultPlanner::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, host->env);
        for (auto &st : predicted) {
            st.counter.count = 0;
            st.current_action = Action::NA;
            st.delay.inDelay = 0;
        }
        trace_default_process_new_plan(host->env, plan_struct, staged_actions, host->window_size);
        return predicted;
    }

    void next_command(::Executor *host, int exec_time_limit,
            std::vector<ExecutionCommand> &agent_command) override {
        DefaultPlanner::execute_next_command(exec_time_limit, agent_command, host->env);
        trace_default_next_command(host->env, agent_command);
    }

    bool mcp(::Executor *host, int agent_id, std::vector<bool> &curr_decision,
            std::vector<ExecutionCommand> &agent_command) override {
        // DEFAULT Executor::mcp in starter-kit was historically unused by
        // default_executor.cpp (it calls free DefaultPlanner::mcp instead), so if
        // we ever land here under runtime DEFAULT it's a logic bug, not benign.
        (void)host;
        (void)agent_id;
        (void)curr_decision;
        (void)agent_command;
        FAILED_ASSERT(201, "Executor::mcp called under ExecutorType::DEFAULT");
        return false;
    }
};

// Персистентный singleton policy на каждый тип (function-local-static): executor
// статеен между тиками, поэтому инстанс долгоживущий (в отличие от make_scheduler).
// Варианты схлопываются как в прежнем executor_backend(): ROLLING / CHAIN_PUSH →
// RollingExecutor с rolling_defaults() / chain_push_defaults(); SMART-семейство →
// SmartExecutor; DEFAULT → DefaultExecutor; неизвестный тип → FAILED_ASSERT +
// DefaultExecutor fallback.
//
// threads пробрасывается в ctor каждого policy (как у make_scheduler). Поскольку
// инстанс — function-local-static, threads фиксируется при первом вызове;
// config.threads — процесс-константа (LORR_THREADS), поэтому последующие вызовы
// с тем же значением ничего не меняют.
Executor &get_executor(ExecutorType type, uint32_t threads) {
    switch (type) {
        case ExecutorType::ROLLING: {
            static rolling_executor::RollingExecutor instance(rolling_defaults(), threads);
            return instance;
        }
        case ExecutorType::CHAIN_PUSH: {
            static rolling_executor::RollingExecutor instance(chain_push_defaults(), threads);
            return instance;
        }
        case ExecutorType::SMART:
        case ExecutorType::SMART_CHAIN:
        case ExecutorType::SMART_ADAPT:
        case ExecutorType::SMART_BEST: {
            static smart_executor::SmartExecutor instance(threads);
            return instance;
        }
        case ExecutorType::LOOKAHEAD: {
            static lookahead_executor::LookaheadExecutor instance(threads);
            return instance;
        }
        case ExecutorType::MICRO: {
            static micro_executor::MicroExecutor instance(threads);
            return instance;
        }
        case ExecutorType::PRIORITY_TPG: {
            static priority_tpg_executor::PriorityTpgExecutor instance(threads);
            return instance;
        }
        case ExecutorType::DEFAULT: {
            static DefaultExecutor instance(threads);
            return instance;
        }
        default:
            break;
    }
    FAILED_ASSERT(202, "get_executor: unreachable executor_type");
    static DefaultExecutor fallback(threads);
    return fallback;
}

} // namespace exec
} // namespace straple


void Executor::initialize(int preprocess_time_limit) {
    // Тест отключён — никакой инициализации executor'а. Не строим TPG, не
    // зовём DefaultPlanner::execute_initialize (тот строит структуры
    // в default_planner). См. также Executor::process_new_plan / next_command.
    if (straple::is_test_disabled(env)) {
        return;
    }
    straple::exec::get_executor(straple::get_config().executor.type, straple::get_config().threads)
            .initialize(this, preprocess_time_limit);
}

std::vector<State> Executor::process_new_plan(
        int sync_time_limit,
        Plan &plan_struct,
        std::vector<std::vector<Action>> &staged_actions) {
    // Тест отключён → не строим TPG, не вызываем executor policy. Pred
    // states = system_states (с обнулённым counter/current_action/delay
    // — те же правки что мы делаем для DefaultPlanner ниже). staged
    // оставляем пустыми для всех агентов: Simulator поставит W каждый тик.
    if (straple::is_test_disabled(env)) {
        const int n = env != nullptr ? env->num_of_agents : 0;
        if (n > 0 && static_cast<int>(staged_actions.size()) < n) {
            staged_actions.resize(static_cast<size_t>(n));
        }
        for (int i = 0; i < n; i++) {
            staged_actions[static_cast<size_t>(i)].clear();
        }
        plan_struct.actions.assign(static_cast<size_t>(n), {});
        std::vector<::State> predicted = (env != nullptr) ? env->system_states : std::vector<::State>{};
        if (n > 0 && static_cast<int>(predicted.size()) < n) {
            predicted.resize(static_cast<size_t>(n));
        }
        for (auto &st : predicted) {
            st.counter.count = 0;
            st.current_action = Action::NA;
            st.delay.inDelay = 0;
        }
        (void)sync_time_limit;
        return predicted;
    }
    // PlannerMode::STEP / TICK: bridge возвращает пустой plan.actions
    // (см. planner_dispatch.cpp::plan_paths_impl). Здесь регистрируем
    // side-channel pointer (g_simulator_staged_ptr) и опционально чистим
    // staged. Сам solver запускается в next_command_{step,micro}_planner.
    // Predict-quality здесь НЕ меряется: возвращаемый predicted тривиален
    // (system_states с обнулённым counter), а настоящий предикт этих режимов
    // живёт на step boundary — метрика пишется там (next_command_step_planner:
    // launch-предикт vs actual на consume; next_command_sync_step_planner:
    // нулевой round — солвер видит фактическое состояние; TICK: per-tick
    // resolve от фактического состояния, предикта нет — round'ы не пишутся).
    if (straple::get_config().planner.mode != straple::PlannerMode::DEFAULT) {
        return process_new_plan_micro(env, sync_time_limit, plan_struct, staged_actions);
    }
    // Probe качества прошлого предсказания — ТОЛЬКО в DEFAULT-mode, где
    // curr_states = настоящий forward-предикт прошлого round'а, от которого
    // planner реально планировал (env->system_states — физическое сейчас).
    // Зовём ДО делегации, иначе собственный возврат executor'а обновит
    // predict_states в Simulator и сравнение станет тривиальным.
    log_predict_mismatch(env);
    return straple::exec::get_executor(straple::get_config().executor.type, straple::get_config().threads)
            .process_new_plan(this, sync_time_limit, plan_struct, staged_actions);
}

void Executor::next_command(
        int exec_time_limit,
        std::vector<ExecutionCommand> &agent_command) {
    const auto tick_start_time = std::chrono::steady_clock::now();
    g_step_tick_start = tick_start_time;
    // Тест отключён → STOP для всех. Никаких computations. Simulator поставит W.
    if (straple::is_test_disabled(env)) {
        const int n = env != nullptr ? env->num_of_agents : 0;
        if (n > 0 && static_cast<int>(agent_command.size()) < n) {
            agent_command.resize(static_cast<size_t>(n), ExecutionCommand::STOP);
        }
        for (int i = 0; i < n; i++) {
            agent_command[static_cast<size_t>(i)] = ExecutionCommand::STOP;
        }
        (void)exec_time_limit;
        return;
    }
    // Head-on F deadlock check: до диспатча в backend сканируем
    // env->system_states. Срабатывает для любого executor'а (DEFAULT,
    // ROLLING, SMART, MICRO, PRIORITY_TPG, ...), так как next_command —
    // единая точка входа. См. solution/src/utils/head_on_f_deadlock.hpp.
    if (env != nullptr) {
        straple::check_head_on_F_deadlock(
                env->system_states, env->rows, env->cols,
                env->curr_timestep, "Executor::next_command");
    }

    // Data-driven delay-age tracking: сколько тиков агент непрерывно в delay.
    // Используется SMART delay-моделью предиктора (world.predict_delay) для оценки
    // оставшейся длительности delay. Дёшево (O(N)/тик), не меняет план.
    if (env != nullptr) {
        auto &age = step_delay_age();
        const int n_age = env->num_of_agents;
        if (static_cast<int>(age.size()) != n_age) {
            age.assign(static_cast<size_t>(n_age), 0);
        }
        for (int i = 0; i < n_age; i++) {
            const bool in_delay = static_cast<size_t>(i) < env->system_states.size() &&
                    env->system_states[static_cast<size_t>(i)].delay.inDelay;
            age[static_cast<size_t>(i)] = in_delay ? age[static_cast<size_t>(i)] + 1 : 0;
        }
    }

    // World observe-only трекер (задача 59, Phase 1): наблюдает связку агент↔задача
    // по РЕАЛЬНЫМ позициям + TaskDataCache, копит validation-метрики в metrics.world.
    // Наблюдатель — env/staged_actions не мутирует; сам гейтится по system_timestep.
    // Гейт по runtime-флагу world.observe (default OFF → байт-в-байт, не зовётся);
    // свежий step_delay_age() (обновлён циклом выше) передаётся by-param. Третий
    // аргумент — world.full_state: дополнительно снять ПОЛНЫЙ WorldState этого тика
    // (физика+staged+delay+задачи; substrate предиктора Phase 4).
    if (env != nullptr && straple::get_config().world.observe) {
        straple::bridge::detail::world_observe_tick(
                *env, step_delay_age(), straple::get_config().world.full_state);
    }

    // Execution-side MovementHeatmap fill (stuck_collect_mode==1, default).
    // Один раз на реальный тик, ДО runBackend/launch воркера — наполняет поле
    // из реального состояния, рабочий путь для STEP (см. функцию выше). При
    // stuck_lambda<=0 или collect_mode!=1 — no-op (flagship байт-в-байт).
    collect_movement_heatmap_from_execution(env);

    // STEP_STALE_FLUSH: если на предыдущем тике staged.front() требовал не-W
    // действие (F/R/C), но Simulator оставил агента в той же позиции/ориентации
    // с counter=0 — значит ActionModel отверг requested motion (sweep-collision
    // с resolved neighbor, dependency cycle и т.п.). Без flush'а staged.front()
    // остаётся прежним → каждый следующий тик тот же reject → агент стоит
    // на стале F до boundary T+ac (≤5 тиков на fulfill-A).
    //
    // На warehouse fulfill-A это ~10% агентов per tick (9.5M planner errors
    // за 10000 ticks). Flush W в front заставляет Simulator's consume rule
    // удалить slot → на этом же тике staged[i].front() станет horizon[k+1],
    // даёт шанс другому действию.
    //
    // Применимо для STEP / SYNC_STEP режимов (single source of truth —
    // sim_staged via side-channel). Для DEFAULT/ROLLING/...staged лежит в env,
    // мы не переписываем — staged updates через стандартный pipeline.
    // adaptive-TICK (LORR_TICK_ADAPTIVE_COMMIT) тоже коммитит staged между
    // resolve'ами → ему полезен тот же STALE_FLUSH (под-флаг
    // LORR_TICK_COMMIT_STALE_FLUSH для чистого A/B; un-stick отвергнутого
    // committed-F особенно важен в коридорах tunel).
    static const bool tick_commit_stale_flush = []() {
        const char *p = std::getenv("LORR_TICK_ADAPTIVE_COMMIT");
        const bool adaptive = p != nullptr && p[0] != '\0' && p[0] != '0';
        // STALE_FLUSH ВКЛ по умолчанию при adaptive-commit (bench iter5: +7.5%,
        // закрывает tunel/maze-A/B+room-A/B+rand-A/B/C/D gap до SYNC). Kill-switch LORR_TICK_COMMIT_STALE_FLUSH=0.
        const char *q = std::getenv("LORR_TICK_COMMIT_STALE_FLUSH");
        const bool sub = (q == nullptr || q[0] == '\0') ? true : (q[0] != '0');
        return adaptive && sub;
    }();
    const straple::PlannerMode stale_mode = straple::get_config().planner.mode;
    const bool stale_flush_mode = (stale_mode == straple::PlannerMode::STEP) ||
            (stale_mode == straple::PlannerMode::SYNC_STEP) ||
            (stale_mode == straple::PlannerMode::LEAD_STEP) ||
            (stale_mode == straple::PlannerMode::TICK && tick_commit_stale_flush);
    if (env != nullptr && g_simulator_staged_ptr != nullptr && stale_flush_mode) {
        static std::vector<int> prev_loc;
        static std::vector<int> prev_ori;
        const int n_now = env->num_of_agents;
        if (static_cast<int>(prev_loc.size()) == n_now &&
                static_cast<int>(env->system_states.size()) == n_now) {
            auto &sim_staged = *g_simulator_staged_ptr;
            for (int i = 0; i < n_now; i++) {
                const State &s = env->system_states[i];
                if (s.counter.count != 0) continue;          // mid-primitive — Simulator forces continue
                if (s.delay.inDelay) continue;               // delayed → W natural, не rejection
                if (s.location != prev_loc[i] ||
                        s.orientation != prev_ori[i]) continue; // moved → not stale
                if (i >= static_cast<int>(sim_staged.size())) continue;
                if (sim_staged[i].empty()) continue;
                const Action front = sim_staged[i].front();
                if (front == Action::W || front == Action::NA) continue;
                // Agent stayed put with non-W front → likely ActionModel rejected.
                // Mark W so Simulator's erase rule removes this slot.
                sim_staged[i].front() = Action::W;
            }
        }
        prev_loc.assign(env->system_states.size(), -1);
        prev_ori.assign(env->system_states.size(), -1);
        for (int i = 0; i < n_now && i < static_cast<int>(env->system_states.size()); i++) {
            prev_loc[i] = env->system_states[i].location;
            prev_ori[i] = env->system_states[i].orientation;
        }
    }
    // Диспатч backend'а в lambda — после неё universal head-conflict guard
    // валидирует agent_command от ЛЮБОГО executor'а (DEFAULT / ROLLING /
    // SMART / MICRO / PRIORITY_TPG / step_planner / micro_planner) и
    // защищает от head conflict (head-on F → permanent deadlock).
    auto runBackend = [this, exec_time_limit, &agent_command]() {
    // MICRO_PLANNER=ENABLE: solver отработал в process_new_plan_micro и
    // его horizon уже передан DefaultPlanner-у (TPG построен, plan.actions
    // аппендены в staged). Здесь делегируем DefaultPlanner-у GO/STOP по этому
    // TPG. Только под --combined-mode (--disableStagedActionValidation).
    // PlannerMode::STEP: solver запускается раз в action_cost тиков.
    // Между запусками Simulator продолжает консьюмить horizon из последнего
    // solver call'а. См. next_command_step_planner.
    if (straple::get_config().planner.mode == straple::PlannerMode::STEP) {
        // STEP → фоновый async worker (async_step_planner.cpp::worker_loop диспатчит
        // по planner.type ЯВНЫМ switch'ем + ASSERT на неподдержанный тип). Развилка
        // чисто mode-based, БЕЗ type-gate: режим определяет путь, тип разбирается в
        // worker'е. Запуск worker'а — в launch_async_step_solve_after_guard.
        next_command_step_planner(this, exec_time_limit, agent_command);
        return;
    }
    // PlannerMode::SYNC_STEP: то же что STEP, но без async worker'а —
    // solver зовётся синхронно прямо в main thread на step boundary.
    // См. next_command_sync_step_planner.
    if (straple::get_config().planner.mode == straple::PlannerMode::SYNC_STEP) {
        next_command_sync_step_planner(this, exec_time_limit, agent_command);
        return;
    }
    // PlannerMode::LEAD_STEP: lead-time X (LORR_STEP_LEAD_TICKS). X=0 → синхронный
    // solve на факте boundary (тот же путь, что SYNC_STEP); X>=1 → тот же consume,
    // что STEP (harvest готового horizon от worker'а на boundary). Async launch за X
    // тиков до boundary делается ниже, после guard'а (launch_async_step_solve_after_guard
    // с lead_override=X). См. enum PlannerMode.
    if (straple::get_config().planner.mode == straple::PlannerMode::LEAD_STEP) {
        const int lead_action_cost = std::max(1, (env != nullptr) ? env->max_counter : 1);
        if (step_lead_ticks(lead_action_cost) <= 0) {
            next_command_sync_step_planner(this, exec_time_limit, agent_command);
        } else {
            next_command_step_planner(this, exec_time_limit, agent_command);
        }
        return;
    }
    if (straple::get_config().planner.mode == straple::PlannerMode::TICK) {
        // LORR_TICK_ADAPTIVE_COMMIT (default-off): вместо per-tick re-solve —
        // adaptive whole-fleet commitment (см. next_command_tick_adaptive_commit).
        static const bool tick_adaptive_commit = []() {
            const char *p = std::getenv("LORR_TICK_ADAPTIVE_COMMIT");
            return p != nullptr && p[0] != '\0' && p[0] != '0';
        }();
        if (tick_adaptive_commit) {
            next_command_tick_adaptive_commit(this, exec_time_limit, agent_command);
            return;
        }
        next_command_micro_planner(this, exec_time_limit, agent_command,
                                   straple::get_config().planner.type);
        // 2026-05-11: добавляем sweep-collision финализатор (predict_resolve
        // только, без priority sort и reservation fixpoint). MICRO_PLANNER
        // пишет в staged через side-channel и ставит agent_command=GO для
        // всех. Без финализатора ActionModel downgrade'ит intended F→W при
        // sweep-collision'ах, что копит до 1M+ planner errors на rand-*
        // (vs 23-39k baseline) и -28..-32% throughput.
        //
        // Финализатор берёт staged.front() как intended action, прогоняет
        // recursive sweep-collision resolve (mirror ActionModel.step), и
        // STOP'ит агентов чей requested motion downgrade'нул бы в W.
        // Это НЕ ломает координацию solver'а (как делал full PRIORITY_TPG
        // финализатор с priority sort), а только устраняет физически
        // невозможные движения.
        //
        // Управление: LORR_MICRO_PLANNER_FINALIZE=1 — включить (default OFF).
        // Default OFF: 2026-05-11 bench показал mixed результаты:
        // rand-C +16.4% (errors 1.3M→563k), но maze-B -60%, simple_6 -22%.
        // На densely-narrow scenarios predict_resolve over-stops valid
        // paravozik из-за recursive dependency cycle break. На E-track
        // включить опционально.
        static const bool finalize_enabled = []() {
            const char *p = std::getenv("LORR_MICRO_PLANNER_FINALIZE");
            if (p == nullptr || p[0] == '\0') {
                return false;
            }
            return p[0] != '0' || p[1] != '\0';
        }();
        if (finalize_enabled && env != nullptr) {
            const int n = env->num_of_agents;
            std::vector<Action> intended(n, Action::W);
            for (int i = 0; i < n; i++) {
                Action a = Action::W;
                if (agent_command[i] == ExecutionCommand::GO &&
                        i < static_cast<int>(env->staged_actions.size()) &&
                        !env->staged_actions[i].empty()) {
                    a = env->staged_actions[i].front();
                }
                if (env->system_states[i].delay.inDelay) {
                    a = Action::W;
                }
                intended[i] = a;
            }
            std::vector<char> chose_requested;
            straple::priority_tpg_executor::predict_resolve_external(
                    env, env->system_states, intended, chose_requested);
            for (int i = 0; i < n; i++) {
                if (intended[i] != Action::W &&
                        !chose_requested.empty() && !chose_requested[i]) {
                    agent_command[i] = ExecutionCommand::STOP;
                }
            }
        }
        return;
    }
    straple::exec::get_executor(straple::get_config().executor.type, straple::get_config().threads)
            .next_command(this, exec_time_limit, agent_command);
    };
    runBackend();
    // Sync env->staged_actions ← Simulator::staged_actions перед guard'ом.
    // step_planner / micro_planner пишут план напрямую в Simulator::staged_actions
    // через side-channel (g_simulator_staged_ptr), минуя env. env->staged_actions
    // обновляется только на следующем sync_shared_env_executor (=начало след.
    // тика). Без этого sync'а guard видит stale копию и не может валидировать
    // свежий план от step_planner backend'а. Для других backend'ов это no-op:
    // они либо не трогают staged_actions (DEFAULT/ROLLING/...) либо
    // g_simulator_staged_ptr == nullptr.
    if (env != nullptr && g_simulator_staged_ptr != nullptr) {
        env->staged_actions = *g_simulator_staged_ptr;
    }
    // LORR_STEP_USE_EXECUTOR (default OFF): в STEP/SYNC_STEP step-planner выставил
    // «GO всем». Теперь, когда horizon синхронизирован в env->staged_actions,
    // отдаём решение GO/STOP реальному executor policy (executor.type). Guard ниже
    // остаётся backstop'ом. При OFF agent_command остаётся как у step-planner'а.
    //
    // Self-sufficient policy (PRIORITY_TPG/LOOKAHEAD/MICRO) пересобирают решение из
    // env каждый тик — достаточно next_command. TPG-строящие (ROLLING/CHAIN_PUSH/
    // SMART*) держат executor->tpg с жёстким инвариантом tpg[sys_loc[i]].front()==i
    // (SMART ASSERT 411/424, Rolling chain-push). В STEP их process_new_plan
    // пропущена, а side-channel-горизонт инвариант не поддерживает. Поэтому КАЖДЫЙ
    // тик пересобираем tpg с нуля из текущего остатка горизонта:
    //   clear tpg → seed current positions (устанавливает инвариант) →
    //   их pnp (forward-резервы + перезапись staged) → next_command.
    // Это эмулирует DEFAULT-pipeline покадрово. DEFAULT executor не поддержан —
    // он держит глобальный (не executor->tpg) tpg + first_execution guard.
    {
        const straple::PlannerMode pmode = straple::get_config().planner.mode;
        const bool step_like = (pmode == straple::PlannerMode::STEP ||
                                pmode == straple::PlannerMode::SYNC_STEP ||
                                pmode == straple::PlannerMode::LEAD_STEP);
        const straple::ExecutorType etype = straple::get_config().executor.type;
        if (env != nullptr && g_simulator_staged_ptr != nullptr &&
                step_use_executor_enabled() && !step_raw_horizon_enabled() && step_like &&
                etype != straple::ExecutorType::DEFAULT) {
            straple::exec::Executor &policy = straple::exec::get_executor(etype, straple::get_config().threads);
            const int n = env->num_of_agents;
            if (executor_needs_step_pnp(etype) && n > 0) {
                auto &sim_staged = *g_simulator_staged_ptr;
                if (static_cast<int>(sim_staged.size()) < n) {
                    sim_staged.resize(static_cast<size_t>(n));
                }
                // (1) plan = текущий остаток горизонта, выровненный в прямоугольник
                // W-pad: get_action_horizon даёт неравные длины, а pnp итерирует
                // plan[i][t] по plan[0].size() без bounds-check → OOB. W безвреден
                // (pnp его не резервирует и не аппендит в staged).
                Plan horizon_plan;
                horizon_plan.actions = env->staged_actions;
                if (static_cast<int>(horizon_plan.actions.size()) < n) {
                    horizon_plan.actions.resize(static_cast<size_t>(n));
                }
                size_t plan_len = 0;
                for (const auto &row : horizon_plan.actions) {
                    plan_len = std::max(plan_len, row.size());
                }
                for (auto &row : horizon_plan.actions) {
                    row.resize(plan_len, Action::W);
                }
                // (2) Сброс tpg + seed текущих позиций → инвариант
                // tpg[sys_loc[i]].front()==i, на который рассчитаны pnp/next_command.
                // predicted_states = факт (база forward'а в pnp).
                const int tpg_size = static_cast<int>(this->tpg.size());
                for (auto &queue : this->tpg) {
                    queue.clear();
                }
                this->predicted_states = env->system_states;
                for (int i = 0; i < n; i++) {
                    const int loc = env->system_states[static_cast<size_t>(i)].location;
                    if (loc >= 0 && loc < tpg_size) {
                        this->tpg[static_cast<size_t>(loc)].push_back(i);
                    }
                }
                // SMART pnp делает window-шаговую mcp-forward-симуляцию, которая в
                // STEP (остаток-горизонт + покадровый reseed tpg) уводит агента в
                // чужую seed-клетку → ломает инвариант tpg[loc].front()==i (ASSERT
                // 411/424). При window=1 mcp на один шаг инвариант держит. Каждая
                // ячейка бенча — один executor.type, поэтому правка window_size
                // локальна для SMART-процесса; Rolling/Chain window не читают (no-op).
                this->window_size = 1;
                // (3) pnp строит forward-резервы и перезаписывает staged из плана.
                for (auto &queue : sim_staged) {
                    queue.clear();
                }
                policy.process_new_plan(this, exec_time_limit, horizon_plan, sim_staged);
                env->staged_actions = sim_staged;  // resync: pnp изменил staged
            }
            policy.next_command(this, exec_time_limit, agent_command);
        }
    }
    // Universal head-conflict guard: после того, как backend вернул
    // agent_command, пост-фактум валидируем и переписываем GO→STOP для
    // агентов, которые попытались бы войти в head conflict (head-on F или
    // 2+ агентов в одну клетку → permanent deadlock через F primitive).
    // Срабатывает для ЛЮБОГО backend — поэтому head conflict блокируется
    // независимо от того, какой executor (DEFAULT / ROLLING / SMART / MICRO /
    // PRIORITY_TPG / step_planner / micro_planner).
    // См. solution/src/utils/head_conflict_guard.hpp.
    //
    // LORR_STEP_RAW_HORIZON: в STEP/SYNC_STEP пропускаем guard — Simulator
    // исполняет чистый planner-horizon без executor-коррекции (изоляция вклада
    // guard'а). Default OFF → guard работает как раньше.
    // Число GO→STOP, перебитых guard'ом — диагностика head-conflict давления по
    // тикам (под LORR_STATS попадает в metrics.executor.series.headguard_rewrites).
    // Значение уже вычисляет сам guard; ловим его return бесплатно.
    [[maybe_unused]] int headguard_rewrites_this_tick = 0;
    {
        const straple::PlannerMode guard_mode = straple::get_config().planner.mode;
        const bool guard_step_like = (guard_mode == straple::PlannerMode::STEP ||
                                      guard_mode == straple::PlannerMode::SYNC_STEP ||
                                      guard_mode == straple::PlannerMode::LEAD_STEP);
        if (!(guard_step_like && step_raw_horizon_enabled())) {
            headguard_rewrites_this_tick =
                    straple::apply_head_conflict_guard(env, agent_command, g_simulator_staged_ptr);
        }
    }

    // Async step planner: снимаем post-guard predicted state и стартуем фоновый
    // solve на следующий boundary. Запускается ровно один раз на период.
    //
    // Predict берётся ПОСЛЕ guard'а, чтобы учесть переписанные F→W у
    // blocked агентов — иначе worker считал бы по неверному staged'у.
    // Запуск фонового worker'а — для ЛЮБОГО STEP-планера (без type-gate, согласовано
    // с mode-based runBackend). worker_loop сам диспатчит по planner.type switch'ем +
    // ASSERT на неподдержанный тип.
    //
    // STEP + coop (default): launch НЕ на boundary-тике, а на СЛЕДУЮЩЕМ (t % period
    // == 1, lead_override = period−1). Boundary-тик несёт только harvest (~90ms);
    // predict-roll (~50ms на 5000 агентов) + launch живут на своём тике под pace —
    // вместе на boundary они превышали move_tl → dead-тик каждый период. Predict
    // при этом на тик короче и включает ФАКТ boundary-тика (точнее). period==1 —
    // вырожденный (harvest и launch на каждом тике, как раньше). Легаси (coop=0):
    // launch на boundary, predict_depth = period.
    //
    // LEAD_STEP: launch за X (=lead) тиков ДО boundary. Predict-глубина = X
    // (lead_override). X=0 (≡SYNC_STEP) обрабатывается синхронно в runBackend —
    // сюда не попадает.
    //
    // Оба режима (STEP+coop и LEAD) запускаются через оконный catch-up
    // (step_launch_catchup_enabled, planning-55): штатно — на тике boundary−lead,
    // но если он проглочен Simulator::move_all_wait — на первом живом тике до
    // boundary с усечённой глубиной. Гарантия: launch не теряется ни при каком X.
    const straple::PlannerMode async_launch_mode =
            (env != nullptr) ? straple::get_config().planner.mode : straple::PlannerMode::NUM;
    if (env != nullptr && g_simulator_staged_ptr != nullptr &&
            (async_launch_mode == straple::PlannerMode::STEP ||
             async_launch_mode == straple::PlannerMode::LEAD_STEP)) {
        const int action_cost = std::max(1, env->max_counter);
        const int current_timestep = env->system_timestep;
        const int lead_ticks = (async_launch_mode == straple::PlannerMode::LEAD_STEP)
                ? step_lead_ticks(action_cost)
                : 0;
        // Оконный catch-up launch (planning-55): job для ближайшего boundary стартует
        // на первом живом тике окна [boundary−lead, boundary) с глубиной predict =
        // остаток до boundary. Boundary-модуль — тот же step_boundary_period, что у
        // harvest'а в next_command_step_planner (когерентно); при дефолте
        // (LORR_STEP_PERIOD unset) period == action_cost.
        const auto launch_windowed = [&](const int boundary_period, const int launch_lead) {
            if (step_launch_catchup_enabled()) {
                const int upcoming_boundary =
                        (current_timestep / boundary_period + 1) * boundary_period;
                const int remaining_ticks = upcoming_boundary - current_timestep;
                if (remaining_ticks <= launch_lead &&
                        g_step_launch_done_boundary < upcoming_boundary) {
                    launch_async_step_solve_after_guard(env, g_simulator_staged_ptr,
                                                        agent_command, remaining_ticks);
                    g_step_launch_done_boundary = upcoming_boundary;
                }
            } else if ((current_timestep + launch_lead) % boundary_period == 0) {
                launch_async_step_solve_after_guard(env, g_simulator_staged_ptr,
                                                    agent_command, launch_lead);
            }
        };
        if (async_launch_mode == straple::PlannerMode::STEP) {
            const int boundary_period = step_boundary_period(action_cost);
            if (step_coop_yield_enabled() && boundary_period > 1) {
                launch_windowed(boundary_period, boundary_period - 1);
            } else if (current_timestep % boundary_period == 0) {
                launch_async_step_solve_after_guard(env, g_simulator_staged_ptr, agent_command);
            }
        } else if (lead_ticks >= 1) {
            launch_windowed(step_boundary_period(action_cost), lead_ticks);
        }

        // Busy-wait до (tick_start + action_time - margin_ms) или пока
        // worker не выйдет из RUNNING (DONE — успел; IDLE — нечего ждать).
        //
        // ПОЧЕМУ: Lifelong simulator (как bench, так и eval) **не делает**
        // realtime sleep между simulator-тиками — каждый next_command
        // вызывается immediately после прошлого. Main thread процессит
        // executor за ~1ms wall → simulator пробегает 3 ticks за ~3ms wall
        // → async worker не успевает завершить EPIBTX solve (~40-50ms
        // на warehouse 5000 agents) до следующего step boundary.
        //
        // 77% boundary'ев main poll'ит worker в state=RUNNING → не получает
        // fresh plan → stale staged → агенты W → катастрофическая регрессия
        // на warehouse. См. step_async_force_commit.md §15.
        //
        // Busy-wait per tick держит main thread в pace = action_time wall.
        // Worker имеет ac × action_time wall = 300ms (ac=3) для solve.
        //
        // ВАЖНО: margin_ms (= 5ms) защищает от Simulator's diff-check
        // (Simulator.cpp:139-157): если executor->next_command занимает
        // > move_time_limit = action_time, simulator вызывает
        // move_all_wait(1) — все агенты W за пропущенный тик. Margin
        // даёт buffer на jitter spin loop'а.
        //
        // Spin loop с проверкой is_running() — выход когда worker отработал
        // ИЛИ когда action_time TL истёк. Никаких sleep'ов — все wall
        // используется для worker'а (он на другом thread).
        const int action_time = std::max(1, env->action_time);
        if (step_coop_yield_enabled()) {
            // Cooperative pace (planning-54): КАЖДЫЙ тик держим main до action_time − margin
            // (=90ms), давая async планеру И шедулеру фоновое время (overlap), пока заняты.
            // planner_solve_deadline arm'им на transfer мс раньше (=80ms) — солвер закруглится
            // с лучшим планом, executor успеет забрать на boundary. Так worker набирает
            // period × 90ms overlap → полный LNS умещается → на boundary готов (block≈0) →
            // нет dead-тиков (Simulator::move) И сильный план. Здесь ТОЛЬКО pace (растягиваем
            // тик, даём worker overlap-время); planner-дедлайн arm'ится на boundary-harvest
            // (когда план реально нужен) — иначе worker вышел бы на 1-м тике, не докрутив period.
            // ТОЛЬКО inter-boundary: на boundary-тике harvest (wait_until в
            // next_command_step_planner) уже держит окно до 90ms; добавлять сюда ещё pace →
            // boundary тик = 2×90ms > move_tl → Simulator::move штампует dead-тик КАЖДЫЙ
            // boundary → freeze (v4-баг). Между boundary worker набирает overlap здесь.
            const bool is_boundary_tick =
                    (current_timestep % step_boundary_period(action_cost)) == 0;
            const int exec_margin = step_coop_yield_margin_ms();
            const auto tick_deadline = tick_start_time +
                    std::chrono::milliseconds(std::max(1, action_time - exec_margin));
            while (!is_boundary_tick && std::chrono::steady_clock::now() < tick_deadline) {
                const bool planner_busy = async_step_planner_singleton().is_running();
                const bool scheduler_busy =
                        straple::get_config().scheduler.mode == straple::SchedulerMode::BACKGROUND
                        && !straple::bridge::detail::async_scheduler_worker_idle();
                if (!planner_busy && !scheduler_busy) {
                    break;
                }
            }
        } else {
            // Легаси (coop off): пейс до action_time − 5, выход когда planner не RUNNING.
            const auto tick_deadline = tick_start_time +
                    std::chrono::milliseconds(std::max(1, action_time - 5));
            while (std::chrono::steady_clock::now() < tick_deadline) {
                if (!async_step_planner_singleton().is_running()) {
                    break;
                }
            }
        }
    }

    // Executor per-tick серия (под -DLORR_STATS): одна запись на sim-тик ПОСЛЕ
    // финального head-conflict guard'а — сколько агентов поехало (GO) / встало
    // (STOP) на этом тике. Кривые «как диспатчился флот» для metrics_viewer.html.
    // Без LORR_STATS весь блок компилируется прочь (нулевой overhead в submission).
#ifdef LORR_STATS
    if (env != nullptr) {
        // soft-deadlock порог: агент без смены клетки/ориентации >= стольких тиков
        // считается «застрявшим» в per-tick кривой metrics.executor.series.agents_stuck.
        constexpr int kStuckTicksThreshold = 100;
        straple::ExecutorInfo exec_stat;
        exec_stat.tick = env->system_timestep;
        exec_stat.n_agents = env->num_of_agents;
        exec_stat.executor_type = static_cast<int>(straple::get_config().executor.type);
        exec_stat.headguard_rewrites = headguard_rewrites_this_tick;
        const ExecDiag &diag = exec_diag_state();  // consecutive_stuck с прошлого тика (1-тик лаг)
        const bool stuck_ready =
                static_cast<int>(diag.consecutive_stuck.size()) >= env->num_of_agents;
        const bool states_ready =
                static_cast<int>(env->system_states.size()) >= env->num_of_agents;
        const int command_count =
                std::min(env->num_of_agents, static_cast<int>(agent_command.size()));
        for (int i = 0; i < command_count; i++) {
            if (agent_command[static_cast<size_t>(i)] == ExecutionCommand::GO) {
                exec_stat.agents_go++;
            } else {
                exec_stat.agents_stop++;
            }
            if (states_ready && env->system_states[static_cast<size_t>(i)].delay.inDelay) {
                exec_stat.agents_in_delay++;
            }
            if (stuck_ready &&
                    diag.consecutive_stuck[static_cast<size_t>(i)] >= kStuckTicksThreshold) {
                exec_stat.agents_stuck++;
            }
        }
        straple::executor_observe(exec_stat);
    }
#endif

    // Environment per-tick серия (под -DLORR_STATS): один снимок физического
    // состояния карты на sim-тик (агентов в движении / стоящих / занятых клеток),
    // снимается из env->system_states в отдельной функции
    // environment_observe_tick (environment_series.hpp). Без LORR_STATS — no-op.
#ifdef LORR_STATS
    straple::environment_observe_tick(env);
    // Ресурсная серия (RSS/CPU/threads процесса, resource_series.hpp): обновляем
    // ось X (sim-тик) и лениво стартуем фоновый сэмплер (~1 Гц) первым тиком.
    straple::resource_series_note_tick(env != nullptr ? env->curr_timestep : 0);
#endif

    // EXEC_DIAG: per-tick stats update + checkpoint каждые 4000 ticks.
    // На checkpoint thresholds → ASSERT, server reports message в submission
    // output (verbose stderr line + assertion file:line).
    exec_diag_update(env, g_simulator_staged_ptr);
    exec_diag_checkpoint(env);
}

bool Executor::mcp(
        int agent_id,
        std::vector<bool> &curr_decision,
        std::vector<ExecutionCommand> &agent_command) {
    return straple::exec::get_executor(straple::get_config().executor.type, straple::get_config().threads)
            .mcp(this, agent_id, curr_decision, agent_command);
}
