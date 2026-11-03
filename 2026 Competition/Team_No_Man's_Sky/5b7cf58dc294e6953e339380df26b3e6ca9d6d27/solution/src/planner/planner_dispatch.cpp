#include <bridge/shared_env_bridge_internal.hpp>
#include <planner/planner_dispatch.hpp>
#include <planner/planner_metrics.hpp>

#include "ActionModel.h"
#include "const.h"
#include "Plan.h"
#include "SharedEnv.h"
#include "States.h"
#include "Tasks.h"
#include <environment/action_model.hpp>
#include <environment/environment.hpp>
#include <environment/graph.hpp>
#include <environment/graph_guidance.hpp>
#include <environment/guidance_map.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/position.hpp>
#include <environment/robot.hpp>
#include <environment/task.hpp>
#include <planner/causal_pibt/planner.hpp>
#include <planner/tfog_pibt/planner.hpp>
#include <planner/traffic_flow/traffic_flow.hpp>
#include <planner/epibt/epibt.hpp>
#include <planner/epibt/epibt_lns.hpp>
#include <planner/epibt/pepibt_lns.hpp>
#include <planner/epibt/operations.hpp>
#include <planner/epibt/operations_map.hpp>
#include <planner/epibtx/epibtx.hpp>
#include <planner/epibtx_astar/epibtx_astar.hpp>
#include <planner/epibtx2/epibtx2.hpp>
#include <planner/epibtx2_lns/epibtx2_lns.hpp>
#include <planner/epibtx_lns/epibtx_lns.hpp>
#include <planner/pepibtx/pepibtx_lns2.hpp>
#include <planner/epibtx_snapshot/epibtx_snapshot.hpp>
#include <planner/epibtx_tick/epibtx_tick.hpp>
#include <planner/epibtx_tick/epibtx_tick_lns.hpp>
#include <planner/msepibtx/msepibtx.hpp>
#include <planner/msepibtx/msepibtx_tick.hpp>
#include <planner/msepibtx/msepibtx_tick_lns.hpp>
#include <planner/msepibtx/msepibtx_lns.hpp>
#include <planner/msepibtx/msepibtx_lns2.hpp>
#include <planner/msepibtx/msepibtx_lns3.hpp>
#include <planner/msepibtx/pmsepibtx_lns.hpp>
#include <planner/msepibtx/pmsepibtx_lns2.hpp>
#include <planner/msepibtx/pmsepibtx_lns3.hpp>
#include <planner/msepibtx/pmsepibtx_lns4.hpp>
#include <planner/msepibtx/pmsepibtx_lns5.hpp>
#include <planner/msepibtx/pmsepibtx_lns6.hpp>
#include <planner/msepibtx/pmsepibtx_lns7.hpp>
#include <planner/msepibtx/pmsepibtx_lns8.hpp>
#include <planner/msepibtx/pmsepibtx_lns9.hpp>
#include <planner/msepibtx/traffic_counter.hpp>
#include <planner/pibt/pibt.hpp>
#include <utils/config.hpp>
#include <utils/assert.hpp>
#include <utils/debug_log.hpp>
#include <utils/log.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace straple::bridge::detail {


#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
namespace {

[[nodiscard]] char lorr_action_char(::Action a) {
    switch (a) {
    case FW:
        return 'F';
    case CR:
        return 'R';
    case CCR:
        return 'C';
    case W:
        return 'W';
    case NA:
        return 'T';
    default:
        return '?';
    }
}

void debug_log_plan_header(int bridge_plan_idx, int planning_timestep, int min_plan_steps, int num_agents) {
    LOG(PLAN, TRACE,"[DEBUG] bridge_plan_idx=", bridge_plan_idx, " planning_timestep=", planning_timestep,
              " min_plan_steps=", min_plan_steps, " num_agents=", num_agents);
}

void debug_log_straple_actions(const char *label, const std::vector<straple::ActionType> &at) {
    std::string row;
    for (const straple::ActionType x : at) {
        row += ' ';
        row += straple::action_to_char(x);
    }
    LOG(PLAN, TRACE,"[DEBUG] ", label, " straple_ActionType:", row);
}

void debug_log_lorr_first_column(const char *label, const std::vector<::Action> &col) {
    std::string row;
    for (const ::Action a : col) {
        row += ' ';
        row += lorr_action_char(a);
    }
    LOG(PLAN, TRACE,"[DEBUG] ", label, " LoRR_first_timestep_column:", row);
}

void debug_log_plan_columns(const Plan &plan, int min_plan_steps, int num_agents) {
    LOG(PLAN, TRACE,"[DEBUG] LoRR plan (agent x timestep 0..", (min_plan_steps - 1), "):");
    for (int a = 0; a < num_agents; a++) {
        const auto &row = plan.actions[static_cast<size_t>(a)];
        const int lim = std::min(min_plan_steps, static_cast<int>(row.size()));
        std::string cells;
        for (int t = 0; t < lim; t++) {
            cells += ' ';
            cells += lorr_action_char(row[static_cast<size_t>(t)]);
        }
        LOG(PLAN, TRACE,"[DEBUG]   agent ", a, ":", cells);
    }
}

void debug_log_epibt_horizon(const char *label, const std::vector<std::vector<straple::ActionType>> &horizon) {
    LOG(PLAN, TRACE,"[DEBUG] ", label, " epibt_action_horizon (", horizon.size(), " agents):");
    for (size_t r = 0; r < horizon.size(); r++) {
        std::string cells;
        for (const straple::ActionType x : horizon[r]) {
            cells += ' ';
            cells += straple::action_to_char(x);
        }
        LOG(PLAN, TRACE,"[DEBUG]   agent ", r, ":", cells);
    }
}

void debug_log_epibt_desires(const std::vector<uint32_t> &desires) {
    const auto &ops = straple::get_operations();
    std::ostringstream row;
    for (size_t r = 0; r < desires.size(); r++) {
        row << " a" << r << '=';
        if (desires[r] < ops.size()) {
            row << desires[r] << '(' << ops[desires[r]] << ')';
        } else {
            row << desires[r] << "(?)";
        }
    }
    LOG(PLAN, TRACE,"[DEBUG] epibt_desires (operation_index, macro_string):", row.str());
}

} // namespace
#endif

// Causal PIBT / PIBT_TF runtime state. Shared by both planner types — the
// difference lives inside CausalPIBT::plan via PlannerType::PIBT_TF checks.
// Used from plan_paths_causal() which is called from plan_paths_impl's runtime
// dispatch (no more compile-time gating).
Environment g_causal_env;
CausalPIBT g_causal_pibt;
bool g_causal_started = false;

// TFOG_PIBT runtime state — солошная реализация Traffic-Flow-Optimised
// Guided PIBT в solution/src/planner/tfog_pibt/. Не пересекается с CausalPIBT
// (отдельный класс, отдельный Environment-снимок).
Environment g_tfog_env;
TfogPibtPlanner g_tfog_planner;
bool g_tfog_started = false;

void fill_causal_env_from_shared(SharedEnvironment *src, Environment *dst) {
    dst->num_of_agents = src->num_of_agents;
    dst->rows = src->rows;
    dst->cols = src->cols;
    dst->map = src->map;
    dst->curr_timestep = src->curr_timestep;
    dst->goal_locations.assign(static_cast<size_t>(src->num_of_agents), {});
    const size_t src_gl = src->goal_locations.size();
    for (int i = 0; i < src->num_of_agents; i++) {
        const size_t ui = static_cast<size_t>(i);
        if (ui < src_gl) {
            for (const auto &pr : src->goal_locations[ui]) {
                dst->goal_locations[ui].push_back(clamp_cell_index(src, pr.first, "goal_locations", static_cast<int>(i)));
            }
        }
    }
    dst->curr_states.resize(static_cast<size_t>(src->num_of_agents));
    for (int i = 0; i < src->num_of_agents; i++) {
        ::State st = planning_state(src, i);
        clamp_agent_on_grid(src, st, "fill_causal_env_from_shared", i);
        dst->curr_states[static_cast<size_t>(i)] = straple::State(st.location, st.timestep, st.orientation);
    }
}

void plan_paths_tfog_pibt(SharedEnvironment *env, Plan &plan, TimePoint end_time,
        const std::vector<::State> &phy_snap, int min_plan_steps, int bridge_plan_idx) {
    if (!g_tfog_started) {
        fill_causal_env_from_shared(env, &g_tfog_env);
        g_tfog_planner.initialize(&g_tfog_env);
        g_tfog_started = true;
    }
    fill_causal_env_from_shared(env, &g_tfog_env);
    // Подкрутить HM rows для всех активных таргетов: Lazy-режим иначе вернёт
    // upper-bound от manhattan, что съест точность guide-эвристики.
    const TimePoint now = get_now();
    const TimePoint sync_deadline = (end_time > now) ? (now + (end_time - now) / 2) : now;
    sync_hm_targets(env, sync_deadline);

    // Multi-step rollout: за один планинг строим полный horizon на min_plan_steps
    // шагов — иначе из ~20-шагового бюджета executor увидит только первый ход
    // плюс хвост wait'ов (см. fill_plan_with_waits_after_first), и throughput
    // падает в разы по сравнению с DEFAULT/EPIBT на open-картах. См. результаты
    // benchmark в results/benchmark_results_*.csv до этого fix'а.
    std::vector<std::vector<ActionType>> horizon;
    g_tfog_planner.plan_multi_step(end_time, horizon, &g_tfog_env, min_plan_steps);

#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
    {
        const int tick0 = phy_snap.empty() ? 0 : phy_snap[0].timestep;
        debug_log_plan_header(bridge_plan_idx, tick0, min_plan_steps, env->num_of_agents);
        debug_log_epibt_horizon("TfogPibtPlanner horizon", horizon);
    }
#endif
    // Симулируем только первое действие на ActionModel'е — для логов /
    // валидации (как у EPIBT-family и CausalPIBT раньше делал
    // fill_plan_with_waits_after_first). Шаги [1..min_plan_steps) в horizon
    // выдаются executor'у напрямую через fill_plan_from_epibt_horizon.
    {
        std::vector<::Action> first_col(static_cast<size_t>(env->num_of_agents), W);
        for (int i = 0; i < env->num_of_agents; i++) {
            const std::vector<ActionType> &row = horizon[static_cast<size_t>(i)];
            if (!row.empty()) {
                first_col[static_cast<size_t>(i)] = straple_action_type_to_lorr(row.front());
            }
        }
        std::vector<::State> prev = phy_snap;
        if (prev.size() != static_cast<size_t>(env->num_of_agents)) {
            prev.resize(static_cast<size_t>(env->num_of_agents));
            for (int i = 0; i < env->num_of_agents; i++) {
                prev[static_cast<size_t>(i)] = planning_state(env, i);
            }
        }
        log_geo_snapshot(env, prev, first_col, bridge_plan_idx);
        const int tick = prev.empty() ? 0 : prev[0].timestep;
        Grid grid_lorr = temp_grid_from_shared_env(env);
        ActionModelWithRotate model(grid_lorr, action_model_agent_size());
        model.step(prev, first_col, tick);
    }
    fill_plan_from_epibt_horizon(horizon, min_plan_steps, plan, env->num_of_agents);
#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
    debug_log_plan_columns(plan, min_plan_steps, env->num_of_agents);
#endif
}

// Простая симуляция одного действия для rollout-фазы TFOG_EPIBT. Не
// использует ActionModelWithRotate (там много логики про boxes/delays/swept
// motion, которая давала obstacle в roll[i].location при некоторых ходах
// rotate-в-стену). Здесь — только логика "ориентация ↑/↓/W; FW двигает
// если впереди не стена". Совпадает с TfogPibtPlanner::rollout_state.
[[nodiscard]] ::State tfog_epibt_rollout_one(const ::State &before, ::Action action,
        const SharedEnvironment *env) {
    ::State after = before;
    after.timestep = before.timestep + 1;
    if (action == CR) {
        after.orientation = (before.orientation + 1) % 4;
        return after;
    }
    if (action == CCR) {
        after.orientation = (before.orientation + 3) % 4;
        return after;
    }
    if (action != FW) {
        return after;
    }
    int delta = 0;
    switch (before.orientation) {
        case 0: delta = 1; break;
        case 1: delta = env->cols; break;
        case 2: delta = -1; break;
        case 3: delta = -env->cols; break;
        default: return after;
    }
    const int next = before.location + delta;
    if (next < 0 || next >= static_cast<int>(env->map.size())) {
        return after;
    }
    if (env->map[static_cast<size_t>(next)] != 0) {
        return after;// упёрлись в стену — остаёмся (НЕ обновляем location)
    }
    // Запрет диагональных переходов через грань (col=0 → col=cols-1 при FW west и т.п.).
    const int row_before = before.location / env->cols;
    const int row_after = next / env->cols;
    if (delta == 1 || delta == -1) {
        if (row_before != row_after) {
            return after;
        }
    }
    after.location = next;
    return after;
}

// Generic-обёртка для TFOG_EPIBT / TFOG_EPIBTX. Solver — параметризованный
// тип: строится через `SolverT(robots, deadline, seed)`, имеет `solve()` и
// `get_actions()` (см. EPIBT/EPIBTX hpp). Pipeline идентичен:
//   1. Frank-Wolfe (один раз на planning).
//   2. Цикл min_plan_steps:
//        - fill_robots_from_roll(env, robots, roll)
//        - priority-boost из FW deviation
//        - SolverT solver(robots, per_step_deadline, seed); solve()
//        - берём первое действие → horizon, симулируем roll через
//          tfog_epibt_rollout_one.
//   3. Пишем horizon в plan.actions через fill_plan_from_epibt_horizon.
//
// log_label — короткое имя для LORR_LOG_LEVEL (TFOG_EPIBT / TFOG_EPIBTX).
// ctx_label — для clamp_agent_on_grid диагностики.
template <typename SolverT>
void plan_paths_tfog_epibt_generic(SharedEnvironment *env, Plan &plan, TimePoint end_time,
        int min_plan_steps, int bridge_plan_idx,
        const char *ctx_label, const char *log_label) {
    if (!g_tfog_started) {
        fill_causal_env_from_shared(env, &g_tfog_env);
        g_tfog_planner.initialize(&g_tfog_env);
        g_tfog_started = true;
    }
    fill_causal_env_from_shared(env, &g_tfog_env);
    const TimePoint now = get_now();
    const TimePoint hm_sync_deadline = (end_time > now) ? (now + (end_time - now) / 4) : now;
    sync_hm_targets(env, hm_sync_deadline);

    const TimePoint fw_now = get_now();
    TimePoint fw_deadline = fw_now;
    if (end_time > fw_now) {
        fw_deadline = fw_now + (end_time - fw_now) / 2;
    }
    g_tfog_planner.refresh_traffic_flow(fw_deadline, &g_tfog_env);

    std::vector<::State> roll(static_cast<size_t>(env->num_of_agents));
    for (int i = 0; i < env->num_of_agents; i++) {
        roll[static_cast<size_t>(i)] = planning_state(env, i);
        clamp_agent_on_grid(env, roll[static_cast<size_t>(i)], ctx_label, i);
    }

    std::vector<std::vector<ActionType>> horizon(static_cast<size_t>(env->num_of_agents));

#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
    {
        const int tick0 = roll.empty() ? 0 : roll[0].timestep;
        debug_log_plan_header(bridge_plan_idx, tick0, min_plan_steps, env->num_of_agents);
    }
#else
    (void)bridge_plan_idx;
    (void)log_label;
#endif

    std::vector<int> deviations;
    g_tfog_planner.get_deviations(&g_tfog_env, deviations);

    std::vector<uint32_t> epibt_seed(static_cast<size_t>(env->num_of_agents), 0);

    for (int step = 0; step < min_plan_steps; step++) {
        const TimePoint step_now = get_now();
        if (step > 0 && step_now >= end_time) {
            for (int i = 0; i < env->num_of_agents; i++) {
                horizon[static_cast<size_t>(i)].push_back(ActionType::WAIT);
            }
            continue;
        }

        const int steps_left = min_plan_steps - step;
        TimePoint per_step_deadline = end_time;
        if (end_time > step_now && steps_left > 0) {
            const auto remaining = end_time - step_now;
            per_step_deadline = step_now + remaining / steps_left;
        }

        Robots robots(static_cast<uint32_t>(env->num_of_agents));
        fill_robots_from_roll(env, robots, roll);
        assert_epibt_robots_graph_ok(robots);

        for (int i = 0; i < env->num_of_agents; i++) {
            const uint32_t base_pri = robots[static_cast<uint32_t>(i)].priority;
            if (base_pri == static_cast<uint32_t>(-1) || base_pri == 0) {
                continue;
            }
            const int dev = deviations[static_cast<size_t>(i)];
            if (dev <= 0) {
                continue;
            }
            const uint32_t bonus = static_cast<uint32_t>(dev) * 2u;
            const uint32_t clamped = (bonus >= base_pri) ? (base_pri - 1u) : bonus;
            robots[static_cast<uint32_t>(i)].priority = base_pri - clamped;
        }

        SolverT solver(robots, per_step_deadline, epibt_seed);
        solver.solve();
        const std::vector<ActionType> step_actions = solver.get_actions();

        std::vector<::Action> step_lorr(static_cast<size_t>(env->num_of_agents), W);
        for (int i = 0; i < env->num_of_agents; i++) {
            horizon[static_cast<size_t>(i)].push_back(step_actions[static_cast<size_t>(i)]);
            step_lorr[static_cast<size_t>(i)] = straple_action_type_to_lorr(step_actions[static_cast<size_t>(i)]);
        }

        if (step == 0) {
            log_geo_snapshot(env, roll, step_lorr, bridge_plan_idx);
        }
        for (int i = 0; i < env->num_of_agents; i++) {
            roll[static_cast<size_t>(i)] = tfog_epibt_rollout_one(
                    roll[static_cast<size_t>(i)], step_lorr[static_cast<size_t>(i)], env);
        }
    }

#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
    {
        std::string label = std::string(log_label) + " multi-step horizon";
        debug_log_epibt_horizon(label.c_str(), horizon);
    }
#endif
    fill_plan_from_epibt_horizon(horizon, min_plan_steps, plan, env->num_of_agents);
#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
    debug_log_plan_columns(plan, min_plan_steps, env->num_of_agents);
#endif
}

// TFOG_EPIBT: композиция TFO guide phase (Frank-Wolfe из TfogPibtPlanner) +
// multi-step rollout, где на КАЖДОМ шаге запускается полный EPIBT::solve().
//
// Pipeline аналогичен TFOG_PIBT::plan_multi_step:
//   1. Setup state + Frank-Wolfe (один раз).
//   2. Цикл min_plan_steps:
//        - fill_robots_from_roll(env, robots, roll)  ← с актуальным state
//        - priority-boost из FW deviation
//        - EPIBT solver(robots, per_step_deadline, seed=0); solve()
//        - берём ПЕРВОЕ действие horizon[i].front() → step_actions
//        - симулируем step_actions через ActionModelWithRotate (обновляет roll
//          и env->curr_states), чтобы следующий EPIBT-вызов видел актуальные
//          позиции и мог пересчитать конфликты.
//   3. Откат env->curr_states / curr_timestep к началу планинга.
//
// Бюджет дробится: per_step_dl = now + remaining/(num_steps - step). EPIBT
// дороже PIBT — но даёт depth-3 lookahead против depth-1 у Causal PIBT.
//
// Bridge state: g_tfog_planner / g_tfog_env шерится с plan_paths_tfog_pibt.
// LoRR_PLANNER читается на старте процесса и не меняется в рамках одного
// прогона, поэтому конфликта нет. При появлении multi-test режима с разными
// планировщиками в одном процессе понадобится separate-инстанс TfogPibtPlanner.
void plan_paths_tfog_epibt(SharedEnvironment *env, Plan &plan, TimePoint end_time,
        const std::vector<::State> &phy_snap, int min_plan_steps, int bridge_plan_idx) {
    (void)phy_snap;
    plan_paths_tfog_epibt_generic<EPIBT>(env, plan, end_time, min_plan_steps,
            bridge_plan_idx, "plan_paths_tfog_epibt", "TFOG_EPIBT");
}

// TFOG_EPIBTX: тот же pipeline, но внутри solve() запускается EPIBTX-solver
// (направленные edge-id, более точная модель ресурсов; см. epibtx.hpp).
void plan_paths_tfog_epibtx(SharedEnvironment *env, Plan &plan, TimePoint end_time,
        const std::vector<::State> &phy_snap, int min_plan_steps, int bridge_plan_idx) {
    (void)phy_snap;
    plan_paths_tfog_epibt_generic<EPIBTX>(env, plan, end_time, min_plan_steps,
            bridge_plan_idx, "plan_paths_tfog_epibtx", "TFOG_EPIBTX");
}

void plan_paths_causal(SharedEnvironment *env, Plan &plan, TimePoint end_time, const std::vector<::State> &phy_snap,
        int min_plan_steps, int bridge_plan_idx) {
    if (!g_causal_started) {
        fill_causal_env_from_shared(env, &g_causal_env);
        CausalPlanner::init_heuristics(&g_causal_env);
        g_causal_pibt.initialize(&g_causal_env);
        g_causal_started = true;
    }
    fill_causal_env_from_shared(env, &g_causal_env);
    std::vector<ActionType> at;
    g_causal_pibt.plan(end_time, at, &g_causal_env);
    plan.actions.assign(static_cast<size_t>(env->num_of_agents), {});
    std::vector<::Action> lo_actions;
    straple_actions_to_lorr(at, env->num_of_agents, lo_actions);
#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
    {
        const int tick0 = phy_snap.empty() ? 0 : phy_snap[0].timestep;
        debug_log_plan_header(bridge_plan_idx, tick0, min_plan_steps, env->num_of_agents);
        debug_log_straple_actions("CausalPIBT::plan", at);
        debug_log_lorr_first_column("after straple_actions_to_lorr", lo_actions);
    }
#endif
    {
        std::vector<::State> prev = phy_snap;
        if (prev.size() != static_cast<size_t>(env->num_of_agents)) {
            prev.resize(static_cast<size_t>(env->num_of_agents));
            for (int i = 0; i < env->num_of_agents; i++) {
                prev[static_cast<size_t>(i)] = planning_state(env, i);
            }
        }
        log_geo_snapshot(env, prev, lo_actions, bridge_plan_idx);
        const int tick = prev.empty() ? 0 : prev[0].timestep;
        Grid grid_lorr = temp_grid_from_shared_env(env);
        ActionModelWithRotate model(grid_lorr, action_model_agent_size());
        model.step(prev, lo_actions, tick);
    }
    fill_plan_with_waits_after_first(lo_actions, min_plan_steps, plan, env->num_of_agents);
#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
    debug_log_plan_columns(plan, min_plan_steps, env->num_of_agents);
#endif
}

// Detection idiom: опциональные getter'ы диагностики солвера. Разные семейства
// планеров имеют разный набор (EPIBTX-цепочка — полный; EPIBT/MSEPIBTX/EPIBTX_TICK —
// только op_*). fill_family_diag заполняет Result.diag_* теми, что реально есть у
// данного Solver (if constexpr), не требуя единого интерфейса.
#define LORR_HAS_GETTER(NAME)                                                          \
    template <class, class = void> struct has_##NAME : std::false_type {};             \
    template <class T>                                                                 \
    struct has_##NAME<T, std::void_t<decltype(std::declval<const T &>().NAME())>>      \
        : std::true_type {}
LORR_HAS_GETTER(get_recursion_total);
LORR_HAS_GETTER(get_max_push_chain_depth);
LORR_HAS_GETTER(get_op_considered);
LORR_HAS_GETTER(get_op_accepted);
LORR_HAS_GETTER(get_build_total);
LORR_HAS_GETTER(get_build_accept_first_try);
LORR_HAS_GETTER(get_build_accept_via_chain);
LORR_HAS_GETTER(get_build_rejected);
LORR_HAS_GETTER(get_build_timeout);
LORR_HAS_GETTER(get_push_chain_count);
LORR_HAS_GETTER(get_push_chain_depths_sum);
LORR_HAS_GETTER(get_agents_wait_final);
LORR_HAS_GETTER(get_agents_move_final);
LORR_HAS_GETTER(get_agents_skipped_init_final);
LORR_HAS_GETTER(get_phase_solve_loop_us);
LORR_HAS_GETTER(get_phase_cleanup_us);
LORR_HAS_GETTER(get_phase_init_smart_dist_us);
LORR_HAS_GETTER(get_lns_sweeps);
#undef LORR_HAS_GETTER

template <class Solver>
static void fill_family_diag(const Solver &solver, Planner::Result &result) {
#ifdef LORR_STATS
    if constexpr (has_get_recursion_total<Solver>::value) {
        result.diag_recursion_total = solver.get_recursion_total();
    }
    if constexpr (has_get_max_push_chain_depth<Solver>::value) {
        result.diag_max_chain_depth = solver.get_max_push_chain_depth();
    }
    if constexpr (has_get_op_considered<Solver>::value) {
        result.diag_op_considered = solver.get_op_considered();
    }
    if constexpr (has_get_op_accepted<Solver>::value) {
        result.diag_op_accepted = solver.get_op_accepted();
    }
    if constexpr (has_get_build_total<Solver>::value) {
        result.diag_build_total = solver.get_build_total();
    }
    if constexpr (has_get_build_accept_first_try<Solver>::value) {
        result.diag_build_accept_first_try = solver.get_build_accept_first_try();
    }
    if constexpr (has_get_build_accept_via_chain<Solver>::value) {
        result.diag_build_accept_via_chain = solver.get_build_accept_via_chain();
    }
    if constexpr (has_get_build_rejected<Solver>::value) {
        result.diag_build_rejected = solver.get_build_rejected();
    }
    if constexpr (has_get_build_timeout<Solver>::value) {
        result.diag_build_timeout = solver.get_build_timeout();
    }
    if constexpr (has_get_push_chain_count<Solver>::value) {
        result.diag_push_chain_count = solver.get_push_chain_count();
    }
    if constexpr (has_get_push_chain_depths_sum<Solver>::value) {
        result.diag_push_chain_depth_sum = solver.get_push_chain_depths_sum();
    }
    if constexpr (has_get_agents_wait_final<Solver>::value) {
        result.diag_agents_wait_final = solver.get_agents_wait_final();
    }
    if constexpr (has_get_agents_move_final<Solver>::value) {
        result.diag_agents_move_final = solver.get_agents_move_final();
    }
    if constexpr (has_get_agents_skipped_init_final<Solver>::value) {
        result.diag_agents_skipped_init = solver.get_agents_skipped_init_final();
    }
    if constexpr (has_get_phase_solve_loop_us<Solver>::value) {
        result.diag_phase_solve_loop_us = solver.get_phase_solve_loop_us();
    }
    if constexpr (has_get_phase_cleanup_us<Solver>::value) {
        result.diag_phase_cleanup_us = solver.get_phase_cleanup_us();
    }
    if constexpr (has_get_phase_init_smart_dist_us<Solver>::value) {
        result.diag_phase_init_smart_dist_us = solver.get_phase_init_smart_dist_us();
    }
    if constexpr (has_get_lns_sweeps<Solver>::value) {
        result.diag_lns_sweeps = solver.get_lns_sweeps();
    }
#else
    (void) solver;
    (void) result;
#endif
}

template <class Solver, class RunFn>
static void run_epibt_family_solver(Solver &solver, Planner::Result &result,
        RunFn &&solve_fn, const char *raw_horizon_label) {
    solve_fn(solver);
    result.horizon = solver.get_action_horizon();
    // Снимаем диагностику солвера за окно → result.diag_* (через worker/sync в
    // EpibtxCallStat → metrics.planner.<family>.*). Под LORR_STATS; иначе no-op.
    fill_family_diag(solver, result);
#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
    debug_log_epibt_horizon(raw_horizon_label, result.horizon);
    debug_log_epibt_desires(solver.get_desires());
#else
    (void)raw_horizon_label;
#endif
}

// Planner (Request / Result / get / get_impl / set_persistent) перенесён в
// planner_dispatch.hpp — единая абстракция, доступная всем planner mode.

void plan_paths_epibt_family(SharedEnvironment *env, Plan &plan, TimePoint end_time,
        const std::vector<::State> &phy_snap, int min_plan_steps, int bridge_plan_idx,
        const Planner &planner) {
    (void)phy_snap;
    // Ensure HM rows exist for every task waypoint we may query below. No-op
    // for Kind::Precomputed; parallel rebuild for Kind::Lazy с deadline, чтобы
    // вылет по таймеру не съел весь end_time планировщика. Оставляем планировщику
    // как минимум половину бюджета (non-built rows → manhattan × max_weight_ при get()).
    const TimePoint now = get_now();
    const TimePoint sync_deadline = (end_time > now) ? (now + (end_time - now) / 2) : now;
    sync_hm_targets(env, sync_deadline);
    std::vector<::State> roll(static_cast<size_t>(env->num_of_agents));
    for (int i = 0; i < env->num_of_agents; i++) {
        roll[static_cast<size_t>(i)] = planning_state(env, i);
        clamp_agent_on_grid(env, roll[static_cast<size_t>(i)], "plan_paths_epibt_family", i);
    }
    // EPIBT: vertex reservations use graph node (cell+dir); duplicate grid cells with different orientation are OK.
    Grid grid_lorr = temp_grid_from_shared_env(env);
    ActionModelWithRotate model(grid_lorr, action_model_agent_size());
    std::vector<ActionType> at;
    std::vector<std::vector<ActionType>> epibt_action_horizon;
    {
        Robots robots(static_cast<uint32_t>(env->num_of_agents));
        fill_robots_from_roll(env, robots, roll);
        assert_epibt_robots_graph_ok(robots);
        // Update TrafficCounter ДО создания планера, чтобы первый
        // smart_dist read'у уже видел текущий tick. Активно только при
        // traffic_lambda > 0 (write — single-threaded, до portfolio split).
        if (get_config().planner.epibt.traffic_lambda > 0.0) {
            const uint32_t now_tick = roll.empty()
                                              ? 0u
                                              : static_cast<uint32_t>(roll[0].timestep);
            TrafficCounter &tc = TrafficCounter::instance();
            tc.ensure_init(get_map().get_size());
            tc.set_decay(get_config().planner.epibt.traffic_decay);
            tc.set_now(now_tick);
            for (uint32_t r = 0; r < robots.size(); r++) {
                const Position p = robots[r].pos;
                tc.on_move(p.get_pos(), p.get_dir());
            }
        }
        // TrafficFlow alignment: iterated best-response для всех агентов до
        // основного MSEPIBTX-solve. Активно при tflow_lambda > 0. Compute
        // single-threaded, paths_/traffic_ потом read-only из get_smart_dist
        // (включая 30-thread portfolio в PMSEPIBTX_LNS).
        //
        // Защиты от регрессии на tight-budget картах:
        //   1. recompute_every — амортизация: пересчёт раз в N plan-calls,
        //      между ними agents движутся по slightly-stale paths (prefix=50
        //      обычно overlap на 5-10 tick'ов).
        //   2. budget guard — если до end_time осталось <100ms, skip compute
        //      целиком (planner успеет хотя бы что-то спланировать).
        //   3. deadline для compute — min(tflow_deadline_ms, 30% remaining).
        if (get_config().planner.epibt.tflow_lambda > 0.0
            || get_config().planner.epibt.tflow_off_path_lambda > 0.0
            || get_config().planner.epibt.tflow_replace_hm) {
            static std::atomic<uint64_t> tflow_call_counter{0};
            const auto &cfg_epibt = get_config().planner.epibt;
            const uint64_t call_idx =
                    tflow_call_counter.fetch_add(1, std::memory_order_relaxed);
            const bool recompute =
                    !get_traffic_flow().is_ready()
                    || (call_idx % cfg_epibt.tflow_recompute_every) == 0u;

            const auto now = get_now();
            const auto remaining = end_time - now;
            // Budget guard: skip TFLOW если осталось <100ms (резерв planner).
            // v3 default — этот же кап работал хорошо.
            constexpr auto kMinResidualBudget = std::chrono::milliseconds(100);
            if (recompute && remaining > kMinResidualBudget) {
                std::vector<uint32_t> start_cells(robots.size(), 0u);
                std::vector<uint32_t> target_cells(robots.size(), 0u);
                for (uint32_t r = 0; r < robots.size(); r++) {
                    // Disabled agent или on-target — оставляем их позиции
                    // в traffic_ (даже single-cell). v3 показал что это
                    // implicitly создаёт "avoid these zones" signal для
                    // real agents — даёт net positive (Bug 4 skip регрессировал).
                    if (robots[r].is_disable()) {
                        continue;  // disabled нет позиции
                    }
                    start_cells[r] = robots[r].pos.get_pos();
                    target_cells[r] = robots[r].target;
                }
                const auto remaining_ms =
                        std::chrono::duration_cast<std::chrono::milliseconds>(
                                remaining);
                // 30% от remaining (v3 default — работало хорошо).
                const auto compute_budget = std::min<std::chrono::milliseconds>(
                        std::chrono::milliseconds(cfg_epibt.tflow_deadline_ms == 0u
                                                          ? 1'000'000
                                                          : cfg_epibt.tflow_deadline_ms),
                        std::max<std::chrono::milliseconds>(
                                std::chrono::milliseconds(30),
                                remaining_ms / 3));
                const TimePoint tflow_deadline = now + compute_budget;
                get_traffic_flow().compute(start_cells, target_cells,
                                           cfg_epibt.tflow_prefix,
                                           cfg_epibt.tflow_iter_multiplier,
                                           cfg_epibt.tflow_congestion_weight,
                                           cfg_epibt.tflow_edge_congestion_weight,
                                           tflow_deadline);
            }
        }
#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
        debug_log_plan_header(bridge_plan_idx, roll.empty() ? 0 : roll[0].timestep, min_plan_steps, env->num_of_agents);
#endif
        std::vector<uint32_t> epibt_seed(static_cast<size_t>(env->num_of_agents), 0);
        Planner::Request request{robots, end_time, epibt_seed,
                static_cast<uint32_t>(min_plan_steps),
                roll.empty() ? 0 : static_cast<int>(roll[0].timestep)};
        Planner::Result result = planner.get(request);
        at = std::move(result.actions);
        epibt_action_horizon = std::move(result.horizon);
        if (result.has_horizon) {
#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
            debug_log_epibt_horizon("EPIBT_family horizon", epibt_action_horizon);
#endif
            epibt_first_primitives_from_horizon(epibt_action_horizon, env->num_of_agents, at);
            std::vector<::Action> lo_actions;
            straple_actions_to_lorr(at, env->num_of_agents, lo_actions);
            const std::vector<::Action> requested_actions = lo_actions;
#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
            debug_log_straple_actions("straple_after_epibt_first_primitives", at);
            debug_log_lorr_first_column("after straple_actions_to_lorr", lo_actions);
#endif
            log_geo_snapshot(env, roll, lo_actions, bridge_plan_idx);
            const int tick = roll.empty() ? 0 : roll[0].timestep;
            (void)model.step(roll, lo_actions, tick);
            log_wait_replacements_if_enabled(requested_actions, lo_actions, model, tick, bridge_plan_idx);
            // Rolling-family (ROLLING / CHAIN_PUSH) нельзя кормить
            // multi-step планами: rolling's first pass counter-unaware +
            // inter-agent collision check отсутствует, два агента
            // "проходят сквозь" друг друга в predicted_states → EPIBT::
            // add_path assert 31 "already used" на следующем планинге.
            // Полный разбор + попытки fix'а + объём работы для полного
            // rewrite'а — diagnostics/rolling_already_used_bug.md.
            //
            // DEFAULT и SMART executor'ы умеют multi-step (SMART — свежий
            // порт default'a в solution/, см. executor_smart_policy.hpp)
            // и получают полный horizon.
            const straple::ExecutorType et = straple::get_config().executor.type;
            const bool rolling_family =
                    (et == straple::ExecutorType::ROLLING ||
                            et == straple::ExecutorType::CHAIN_PUSH);

            if (rolling_family) {
                plan.actions.assign(static_cast<size_t>(env->num_of_agents), {});
                fill_plan_with_waits_after_first(lo_actions, min_plan_steps, plan, env->num_of_agents);
            } else if (!epibt_action_horizon.empty()) {
                fill_plan_from_epibt_horizon(epibt_action_horizon, min_plan_steps, plan, env->num_of_agents);
            } else {
                plan.actions.assign(static_cast<size_t>(env->num_of_agents), {});
                fill_plan_with_waits_after_first(lo_actions, min_plan_steps, plan, env->num_of_agents);
            }
#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
            debug_log_plan_columns(plan, min_plan_steps, env->num_of_agents);
#endif
        } else {
            std::vector<::Action> lo_actions;
            straple_actions_to_lorr(at, env->num_of_agents, lo_actions);
            const std::vector<::Action> requested_actions = lo_actions;
#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
            debug_log_lorr_first_column("after straple_actions_to_lorr", lo_actions);
#endif
            log_geo_snapshot(env, roll, lo_actions, bridge_plan_idx);
            const int tick = roll.empty() ? 0 : roll[0].timestep;
            (void)model.step(roll, lo_actions, tick);
            log_wait_replacements_if_enabled(requested_actions, lo_actions, model, tick, bridge_plan_idx);
            plan.actions.assign(static_cast<size_t>(env->num_of_agents), {});
            fill_plan_with_waits_after_first(lo_actions, min_plan_steps, plan, env->num_of_agents);
#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
            debug_log_plan_columns(plan, min_plan_steps, env->num_of_agents);
#endif
        }
    }
    if (env_flag("LORR_STRAPLE_DEBUG_STATE") && min_plan_steps > 1) {
        std::ostringstream oss;
        oss << "[straple_debug] Straple: one Straple+ActionModel step per plan, up to "
            << (min_plan_steps - 1) << " wait columns (";
        oss << "PIBT / EPIBT family: full honest horizon in plan; geo/model first primitive only";
        oss << ")";
        LOG(PLAN, DEBUG, oss.str());
    }
}

// Конкретные планеры — по одному классу на PlannerType. Каждый наследуется от
// Planner и переопределяет get_impl(): строит свой straple-солвер и снимает horizon
// общим хелпером run_epibt_family_solver (он же логирует под LORR_LOG_LEVEL). Имена
// совпадают с PlannerType, поэтому живут в namespace planners, чтобы не пересекаться
// с одноимёнными классами-солверами straple::EPIBTX и т.п.

// EPIBTX-snapshot dump hook (env-gated LORR_EPIBTX_SNAPSHOT_DUMP, default OFF →
// flagship no-op). Снимает вход планера + эталонный score на сэмплированных
// тиках для оффлайн-стенда tools/epibtx_replay. budget_ms фиксируется ДО solve.
struct EpibtxSnapshotGuard {
    const Planner::Request &request;
    bool want_dump;
    TimePoint started;

    explicit EpibtxSnapshotGuard(const Planner::Request &req)
        : request(req),
          want_dump(epibtx_snapshot_dump_enabled() && epibtx_snapshot_should_dump(req.tick)),
          started(want_dump ? get_now() : TimePoint{}) {}

    void finish(double score, const char *planner_name) const {
        if (!want_dump) {
            return;
        }
        const long long budget_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                request.end_time - started).count();
        epibtx_dump_snapshot(request.robots, request.tick, budget_ms, score, planner_name);
    }
};

// === Persistent EPIBTX-цепочка: один раунд с reuse + op_inherit ВНУТРИ get() ===
// Состояние, которое OWNED-планер (make_planner) хранит между раундами.
struct EpibtxPersistentState {
    std::unique_ptr<Robots> robots;
    std::unique_ptr<PEPIBTX_LNS2> solver;// over-capable база (EPIBTX::solve/solve_mt)
    std::vector<uint32_t> prev_desires;
    std::vector<int> prev_loc;
    std::vector<int> prev_ori;
};

// Один полный раунд для EPIBTX / EPIBTX_LNS / PEPIBTX_LNS(single) / PEPIBTX_LNS2.
// Логика перенесена ДОСЛОВНО из async STEP worker_loop (single-solve ветка):
// подготовка (reuse → copy robots + op_inherit warm-start + clear; либо
// cold-construct) → проходы (per-type) → snapshot → запоминание плана прошлого
// тика. Флагман-portfolio (PEPIBTX_LNS при portfolio_n>1) сюда НЕ попадает —
// он пока остаётся отдельной оркестрацией STEP-воркера.
[[nodiscard]] Planner::Result epibtx_persistent_round(PlannerType planner_type,
                                                      const Planner::Request &request,
                                                      EpibtxPersistentState &state) {
    Planner::Result result;
    result.has_horizon = true;
    const uint32_t n = request.robots.size();
    const TimePoint end_time = request.end_time;
    const int tick = request.tick;
    const bool op_inherit = get_config().planner.epibtx.op_inherit;

    const bool can_reuse =
            state.solver != nullptr && state.robots != nullptr && state.robots->size() == n;
    if (can_reuse) {
        for (uint32_t i = 0; i < n; i++) {
            (*state.robots)[i] = request.robots[i];
        }
        if (op_inherit) {
            state.solver->set_inherited_seed(state.prev_desires, state.prev_loc, state.prev_ori, tick);
            state.solver->set_inherit_bias_active(true);
        }
        state.solver->clear(end_time);
    } else {
        state.robots = std::make_unique<Robots>(n);
        for (uint32_t i = 0; i < n; i++) {
            (*state.robots)[i] = request.robots[i];
        }
        const std::vector<uint32_t> seed(n, 0u);
        state.solver = std::make_unique<PEPIBTX_LNS2>(*state.robots, end_time, seed, get_config().threads);
        state.prev_desires.clear();
        state.prev_loc.clear();
        state.prev_ori.clear();
    }
    state.solver->reset_recursion_total();

    switch (planner_type) {
        case PlannerType::PEPIBTX_LNS: {
            // MT-постройка раундами по priority-order до сходимости + MT-LNS до end_time.
            state.solver->set_mt_mode(true);
            state.solver->solve_mt();
            break;
        }
        case PlannerType::PEPIBTX: {
            // Только MT-постройка раундами до сходимости (без LNS-фазы).
            state.solver->set_mt_mode(false);
            state.solver->solve_mt();
            break;
        }
        case PlannerType::EPIBTX_LNS: {
            state.solver->solve(0xC0FFEEULL);
            break;
        }
        case PlannerType::EPIBTX: {
            state.solver->EPIBTX::solve();// pass 1
            if (op_inherit) {
                state.solver->recompute_objective_unbiased();
            }
            const bool single_pass = get_config().planner.epibtx.single_pass;
            uint32_t max_passes = get_config().planner.epibtx.solve_passes;
            if (single_pass) {
                max_passes = 1;
            } else if (op_inherit && max_passes < 2) {
                max_passes = 2;
            }
            double prev_score = state.solver->EPIBTX::get_score();
            for (uint32_t pass = 1; pass < max_passes; pass++) {
                state.solver->EPIBTX::solve();
                const double cur_score = state.solver->EPIBTX::get_score();
                if (cur_score <= prev_score + 1e-9) {
                    break;
                }
                prev_score = cur_score;
            }
            break;
        }
        default: {
            FAILED_ASSERT(722, "epibtx_persistent_round: planner_type не из EPIBTX-цепочки");
            break;
        }
    }

    if (epibtx_snapshot_dump_enabled() && epibtx_snapshot_should_dump(tick)) {
        const long long snapshot_budget_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(end_time - get_now()).count();
        const char *snapshot_name = planner_type == PlannerType::PEPIBTX_LNS ? "PEPIBTX_LNS"
                                    : planner_type == PlannerType::PEPIBTX    ? "PEPIBTX"
                                    : planner_type == PlannerType::EPIBTX     ? "EPIBTX"
                                                                              : "EPIBTX_LNS";
        epibtx_dump_snapshot(request.robots, tick, snapshot_budget_ms,
                             state.solver->EPIBTX::get_score(), snapshot_name);
    }

    result.diag_recursion_total = state.solver->get_recursion_total();
    result.diag_max_chain_depth = state.solver->get_max_push_chain_depth();
    if (planner_type == PlannerType::EPIBTX_LNS) {
        result.diag_lns_sweeps = state.solver->get_lns_sweeps();
    }
    // Расширенная диагностика EPIBTX-солвера за окно (под LORR_STATS getter'ы дают
    // реальные значения; без флага StatCounter→0 → все поля 0, нулевой overhead).
    result.diag_build_total = state.solver->get_build_total();
    result.diag_build_accept_first_try = state.solver->get_build_accept_first_try();
    result.diag_build_accept_via_chain = state.solver->get_build_accept_via_chain();
    result.diag_build_rejected = state.solver->get_build_rejected();
    result.diag_build_timeout = state.solver->get_build_timeout();
    result.diag_op_considered = state.solver->get_op_considered();
    result.diag_op_accepted = state.solver->get_op_accepted();
    result.diag_push_chain_count = state.solver->get_push_chain_count();
    result.diag_push_chain_depth_sum = state.solver->get_push_chain_depths_sum();
    result.diag_agents_wait_final = state.solver->get_agents_wait_final();
    result.diag_agents_move_final = state.solver->get_agents_move_final();
    result.diag_agents_skipped_init = state.solver->get_agents_skipped_init_final();
    result.diag_phase_solve_loop_us = state.solver->get_phase_solve_loop_us();
    result.diag_phase_cleanup_us = state.solver->get_phase_cleanup_us();
    result.diag_phase_init_smart_dist_us = state.solver->get_phase_init_smart_dist_us();
    if (planner_type == PlannerType::PEPIBTX_LNS || planner_type == PlannerType::PEPIBTX) {
        state.solver->get_mt_diag(result.diag_mt_iterations,
                                  result.diag_mt_chains_accepted,
                                  result.diag_mt_committed_delta);
    }

    result.horizon = state.solver->get_action_horizon();

    if (op_inherit) {
        state.solver->log_inherit_kept(tick);
        state.prev_desires = state.solver->get_desires();
        state.prev_loc.assign(n, 0);
        state.prev_ori.assign(n, 0);
        for (uint32_t i = 0; i < n; i++) {
            state.prev_loc[i] = static_cast<int>(request.robots[i].pos.get_pos());
            state.prev_ori[i] = static_cast<int>(request.robots[i].pos.get_dir());
        }
    }
    return result;
}

// Persistent-состояние для EPIBTX_ASTAR (отдельно от EpibtxPersistentState, т.к.
// солвер — EPIBTX_AstarOps, сиблинг PEPIBTX_LNS2, а не его подтип).
struct EpibtxAstarPersistentState {
    std::unique_ptr<Robots> robots;
    std::unique_ptr<EPIBTX_AstarOps> solver;
    std::vector<uint32_t> prev_desires;
    std::vector<int> prev_loc;
    std::vector<int> prev_ori;
};

// Полный раунд EPIBTX_ASTAR: warm-start (op_inherit / inherited_seed / inherit-bias)
// и multi-pass — ДОСЛОВНО как ветка EPIBTX в epibtx_persistent_round, но солвер —
// EPIBTX_AstarOps (build_candidates перебирает кандидаты по live-резервациям, а не из
// пула). Кэш кандидатов сбрасывается перед КАЖДЫМ solve(): на persistent-инстансе
// объект живёт между тиками/passes, а кандидаты должны строиться заново каждый solve
// (как пул, который init_robot_desires пересоздаёт на каждый pass).
[[nodiscard]] Planner::Result epibtx_astar_persistent_round(const Planner::Request &request,
                                                            EpibtxAstarPersistentState &state) {
    Planner::Result result;
    result.has_horizon = true;
    const uint32_t n = request.robots.size();
    const TimePoint end_time = request.end_time;
    const int tick = request.tick;
    const bool op_inherit = get_config().planner.epibtx.op_inherit;
    straple::g_epibtx_debug_tick = tick;

    const bool can_reuse =
            state.solver != nullptr && state.robots != nullptr && state.robots->size() == n;
    if (can_reuse) {
        for (uint32_t i = 0; i < n; i++) {
            (*state.robots)[i] = request.robots[i];
        }
        if (op_inherit) {
            state.solver->set_inherited_seed(state.prev_desires, state.prev_loc, state.prev_ori, tick);
            state.solver->set_inherit_bias_active(true);
        }
        state.solver->clear(end_time);
    } else {
        state.robots = std::make_unique<Robots>(n);
        for (uint32_t i = 0; i < n; i++) {
            (*state.robots)[i] = request.robots[i];
        }
        const std::vector<uint32_t> seed(n, 0u);
        state.solver = std::make_unique<EPIBTX_AstarOps>(*state.robots, end_time, seed,
                                                         get_config().threads);
        state.prev_desires.clear();
        state.prev_loc.clear();
        state.prev_ori.clear();
    }
    state.solver->reset_recursion_total();

    state.solver->reset_candidate_cache();
    state.solver->EPIBTX::solve();// pass 1
    if (op_inherit) {
        state.solver->recompute_objective_unbiased();
    }
    const bool single_pass = get_config().planner.epibtx.single_pass;
    uint32_t max_passes = get_config().planner.epibtx.solve_passes;
    if (single_pass) {
        max_passes = 1;
    } else if (op_inherit && max_passes < 2) {
        max_passes = 2;
    }
    double prev_score = state.solver->EPIBTX::get_score();
    for (uint32_t pass = 1; pass < max_passes; pass++) {
        state.solver->reset_candidate_cache();
        state.solver->EPIBTX::solve();
        const double cur_score = state.solver->EPIBTX::get_score();
        if (cur_score <= prev_score + 1e-9) {
            break;
        }
        prev_score = cur_score;
    }

    result.diag_recursion_total = state.solver->get_recursion_total();
    result.diag_max_chain_depth = state.solver->get_max_push_chain_depth();
    result.diag_build_total = state.solver->get_build_total();
    result.diag_build_accept_first_try = state.solver->get_build_accept_first_try();
    result.diag_build_accept_via_chain = state.solver->get_build_accept_via_chain();
    result.diag_build_rejected = state.solver->get_build_rejected();
    result.diag_build_timeout = state.solver->get_build_timeout();
    result.diag_op_considered = state.solver->get_op_considered();
    result.diag_op_accepted = state.solver->get_op_accepted();
    result.diag_push_chain_count = state.solver->get_push_chain_count();
    result.diag_push_chain_depth_sum = state.solver->get_push_chain_depths_sum();
    result.diag_agents_wait_final = state.solver->get_agents_wait_final();
    result.diag_agents_move_final = state.solver->get_agents_move_final();
    result.diag_agents_skipped_init = state.solver->get_agents_skipped_init_final();
    result.diag_phase_solve_loop_us = state.solver->get_phase_solve_loop_us();
    result.diag_phase_cleanup_us = state.solver->get_phase_cleanup_us();
    result.diag_phase_init_smart_dist_us = state.solver->get_phase_init_smart_dist_us();

    result.horizon = state.solver->get_action_horizon();

    if (op_inherit) {
        state.solver->log_inherit_kept(tick);
        state.prev_desires = state.solver->get_desires();
        state.prev_loc.assign(n, 0);
        state.prev_ori.assign(n, 0);
        for (uint32_t i = 0; i < n; i++) {
            state.prev_loc[i] = static_cast<int>(request.robots[i].pos.get_pos());
            state.prev_ori[i] = static_cast<int>(request.robots[i].pos.get_dir());
        }
    }
    return result;
}

// Persistent-состояние для EPIBTX2 (отдельно от EpibtxPersistentState, т.к. солвер —
// straple::EPIBTX2 с взведённым collide_enabled, а не over-capable PEPIBTX_LNS2).
struct EpibtxCollidePersistentState {
    std::unique_ptr<Robots> robots;
    std::unique_ptr<EPIBTX2> solver;
    std::vector<uint32_t> prev_desires;
    std::vector<int> prev_loc;
    std::vector<int> prev_ori;
};

// Полный раунд EPIBTX2: warm-start (op_inherit / inherited_seed / inherit-bias) и
// multi-pass — ДОСЛОВНО как ветка EPIBTX в epibtx_persistent_round, но солвер —
// EPIBTX2 (collision-allowance взведён через ctor). Кэша кандидатов нет (build_candidates
// не переопределён — берётся пул robot_desires, как у флагмана).
[[nodiscard]] Planner::Result epibtx2_persistent_round(const Planner::Request &request,
                                                       EpibtxCollidePersistentState &state) {
    Planner::Result result;
    result.has_horizon = true;
    const uint32_t n = request.robots.size();
    const TimePoint end_time = request.end_time;
    const int tick = request.tick;
    const bool op_inherit = get_config().planner.epibtx.op_inherit;
    straple::g_epibtx_debug_tick = tick;

    const bool can_reuse =
            state.solver != nullptr && state.robots != nullptr && state.robots->size() == n;
    if (can_reuse) {
        for (uint32_t i = 0; i < n; i++) {
            (*state.robots)[i] = request.robots[i];
        }
        if (op_inherit) {
            state.solver->set_inherited_seed(state.prev_desires, state.prev_loc, state.prev_ori, tick);
            state.solver->set_inherit_bias_active(true);
        }
        state.solver->clear(end_time);
    } else {
        state.robots = std::make_unique<Robots>(n);
        for (uint32_t i = 0; i < n; i++) {
            (*state.robots)[i] = request.robots[i];
        }
        const std::vector<uint32_t> seed(n, 0u);
        state.solver = std::make_unique<EPIBTX2>(*state.robots, end_time, seed,
                                                 get_config().threads);
        state.prev_desires.clear();
        state.prev_loc.clear();
        state.prev_ori.clear();
    }
    state.solver->reset_recursion_total();

    state.solver->EPIBTX::solve();// pass 1
    if (op_inherit) {
        state.solver->recompute_objective_unbiased();
    }
    const bool single_pass = get_config().planner.epibtx.single_pass;
    uint32_t max_passes = get_config().planner.epibtx.solve_passes;
    if (single_pass) {
        max_passes = 1;
    } else if (op_inherit && max_passes < 2) {
        max_passes = 2;
    }
    double prev_score = state.solver->EPIBTX::get_score();
    for (uint32_t pass = 1; pass < max_passes; pass++) {
        state.solver->EPIBTX::solve();
        const double cur_score = state.solver->EPIBTX::get_score();
        if (cur_score <= prev_score + 1e-9) {
            break;
        }
        prev_score = cur_score;
    }

    result.diag_recursion_total = state.solver->get_recursion_total();
    result.diag_max_chain_depth = state.solver->get_max_push_chain_depth();
    result.diag_build_total = state.solver->get_build_total();
    result.diag_build_accept_first_try = state.solver->get_build_accept_first_try();
    result.diag_build_accept_via_chain = state.solver->get_build_accept_via_chain();
    result.diag_build_rejected = state.solver->get_build_rejected();
    result.diag_build_timeout = state.solver->get_build_timeout();
    result.diag_op_considered = state.solver->get_op_considered();
    result.diag_op_accepted = state.solver->get_op_accepted();
    result.diag_push_chain_count = state.solver->get_push_chain_count();
    result.diag_push_chain_depth_sum = state.solver->get_push_chain_depths_sum();
    result.diag_agents_wait_final = state.solver->get_agents_wait_final();
    result.diag_agents_move_final = state.solver->get_agents_move_final();
    result.diag_agents_skipped_init = state.solver->get_agents_skipped_init_final();
    result.diag_phase_solve_loop_us = state.solver->get_phase_solve_loop_us();
    result.diag_phase_cleanup_us = state.solver->get_phase_cleanup_us();
    result.diag_phase_init_smart_dist_us = state.solver->get_phase_init_smart_dist_us();

    result.horizon = state.solver->get_action_horizon();

    if (op_inherit) {
        state.solver->log_inherit_kept(tick);
        state.prev_desires = state.solver->get_desires();
        state.prev_loc.assign(n, 0);
        state.prev_ori.assign(n, 0);
        for (uint32_t i = 0; i < n; i++) {
            state.prev_loc[i] = static_cast<int>(request.robots[i].pos.get_pos());
            state.prev_ori[i] = static_cast<int>(request.robots[i].pos.get_dir());
        }
    }
    return result;
}

// Persistent-состояние для EPIBTX2_LNS (солвер — straple::EPIBTX2_LNS с взведённым
// collide_enabled; отдельно, как у EPIBTX2/ASTAR).
struct EpibtxCollideLnsPersistentState {
    std::unique_ptr<Robots> robots;
    std::unique_ptr<EPIBTX2_LNS> solver;
    std::vector<uint32_t> prev_desires;
    std::vector<int> prev_loc;
    std::vector<int> prev_ori;
};

// Полный раунд EPIBTX2_LNS: warm-start (op_inherit) + LNS solve(seed) — как ветка
// EPIBTX_LNS в epibtx_persistent_round, но солвер с коллизиями. solve() сам крутит
// LNS до end_time (destroy/repair по cur_score, куда входит штраф коллизий).
[[nodiscard]] Planner::Result epibtx2_lns_persistent_round(const Planner::Request &request,
                                                           EpibtxCollideLnsPersistentState &state) {
    Planner::Result result;
    result.has_horizon = true;
    const uint32_t n = request.robots.size();
    const TimePoint end_time = request.end_time;
    const int tick = request.tick;
    const bool op_inherit = get_config().planner.epibtx.op_inherit;
    straple::g_epibtx_debug_tick = tick;

    const bool can_reuse =
            state.solver != nullptr && state.robots != nullptr && state.robots->size() == n;
    if (can_reuse) {
        for (uint32_t i = 0; i < n; i++) {
            (*state.robots)[i] = request.robots[i];
        }
        if (op_inherit) {
            state.solver->set_inherited_seed(state.prev_desires, state.prev_loc, state.prev_ori, tick);
            state.solver->set_inherit_bias_active(true);
        }
        state.solver->clear(end_time);
    } else {
        state.robots = std::make_unique<Robots>(n);
        for (uint32_t i = 0; i < n; i++) {
            (*state.robots)[i] = request.robots[i];
        }
        const std::vector<uint32_t> seed(n, 0u);
        state.solver = std::make_unique<EPIBTX2_LNS>(*state.robots, end_time, seed,
                                                     get_config().threads);
        state.prev_desires.clear();
        state.prev_loc.clear();
        state.prev_ori.clear();
    }
    state.solver->reset_recursion_total();

    state.solver->solve(0xC0FFEEULL);

    result.diag_recursion_total = state.solver->get_recursion_total();
    result.diag_max_chain_depth = state.solver->get_max_push_chain_depth();
    result.diag_lns_sweeps = state.solver->get_lns_sweeps();
    result.diag_build_total = state.solver->get_build_total();
    result.diag_build_accept_first_try = state.solver->get_build_accept_first_try();
    result.diag_build_accept_via_chain = state.solver->get_build_accept_via_chain();
    result.diag_build_rejected = state.solver->get_build_rejected();
    result.diag_build_timeout = state.solver->get_build_timeout();
    result.diag_op_considered = state.solver->get_op_considered();
    result.diag_op_accepted = state.solver->get_op_accepted();
    result.diag_push_chain_count = state.solver->get_push_chain_count();
    result.diag_push_chain_depth_sum = state.solver->get_push_chain_depths_sum();
    result.diag_agents_wait_final = state.solver->get_agents_wait_final();
    result.diag_agents_move_final = state.solver->get_agents_move_final();
    result.diag_agents_skipped_init = state.solver->get_agents_skipped_init_final();
    result.diag_phase_solve_loop_us = state.solver->get_phase_solve_loop_us();
    result.diag_phase_cleanup_us = state.solver->get_phase_cleanup_us();
    result.diag_phase_init_smart_dist_us = state.solver->get_phase_init_smart_dist_us();

    result.horizon = state.solver->get_action_horizon();

    if (op_inherit) {
        state.solver->log_inherit_kept(tick);
        state.prev_desires = state.solver->get_desires();
        state.prev_loc.assign(n, 0);
        state.prev_ori.assign(n, 0);
        for (uint32_t i = 0; i < n; i++) {
            state.prev_loc[i] = static_cast<int>(request.robots[i].pos.get_pos());
            state.prev_ori[i] = static_cast<int>(request.robots[i].pos.get_dir());
        }
    }
    return result;
}

// Forward-decl: FreshDelegatingPlanner (в namespace planners ниже) делегирует
// сюда; определение get_planner — после namespace planners.
const Planner &get_planner(PlannerType pt);

namespace planners {

class EPIBT final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::EPIBT solver(request.robots, request.end_time, request.seed);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(); }, "EPIBT raw horizon");
        return result;
    }
};

class EPIBT_LNS final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::EPIBT_LNS solver(request.robots, request.end_time, request.seed);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "EPIBT_LNS raw horizon");
        return result;
    }
};

class PEPIBT_LNS final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::PEPIBT_LNS solver(request.robots, request.end_time, request.seed);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "PEPIBT_LNS raw horizon");
        return result;
    }
};

class EPIBTX final : public Planner {
    Result get_impl(const Request &request) const override {
        if (persistent_) {
            return epibtx_persistent_round(PlannerType::EPIBTX, request, pstate_);
        }
        Result result;
        result.has_horizon = true;
        straple::g_epibtx_debug_tick = request.tick;
        const EpibtxSnapshotGuard snapshot_guard(request);
        straple::EPIBTX solver(request.robots, request.end_time, request.seed, get_config().threads);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(); }, "EPIBTX raw horizon");
        snapshot_guard.finish(solver.get_score(), "EPIBTX");
        return result;
    }
    mutable EpibtxPersistentState pstate_;
};

// PEPIBTX — многопоточный plain EPIBTX: только MT-постройка раундами по priority-
// order до сходимости (do_lns_phase=false), тот же движок PEPIBTX_LNS2 что и
// PEPIBTX_LNS. В STEP (persistent_) — owned-инстанс через epibtx_persistent_round;
// в raw — свежий PEPIBTX_LNS2 с set_mt_mode(false). K<=1 → EPIBTX::solve().
class PEPIBTX final : public Planner {
    Result get_impl(const Request &request) const override {
        if (persistent_) {
            return epibtx_persistent_round(PlannerType::PEPIBTX, request, pstate_);
        }
        Result result;
        result.has_horizon = true;
        const EpibtxSnapshotGuard snapshot_guard(request);
        straple::PEPIBTX_LNS2 solver(request.robots, request.end_time, request.seed,
                                      get_config().planner.pepibtx_lns2.threads);
        solver.set_mt_mode(false);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve_mt(); }, "PEPIBTX raw horizon");
        snapshot_guard.finish(solver.get_score(), "PEPIBTX");
        return result;
    }
    mutable EpibtxPersistentState pstate_;
};

// = EPIBTX (рекурсия под копирку), но build_impl перебирает кандидат-операции
// через A* ВНУТРИ рекурсии (build_candidates override видит used_pos/used_edge),
// а не из статического пула. В STEP (persistent_) — owned-инстанс с тем же warm-start
// (op_inherit / inherited_seed), что у флагмана EPIBTX; в raw — свежий инстанс.
class EPIBTX_ASTAR final : public Planner {
    Result get_impl(const Request &request) const override {
        if (persistent_) {
            return epibtx_astar_persistent_round(request, astate_);
        }
        Result result;
        result.has_horizon = true;
        straple::g_epibtx_debug_tick = request.tick;
        straple::EPIBTX_AstarOps solver(request.robots, request.end_time, request.seed,
                                        get_config().threads);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(); }, "EPIBTX_ASTAR raw horizon");
        return result;
    }
    mutable EpibtxAstarPersistentState astate_;
};

// = EPIBTX (рекурсия под копирку), но с параметризуемой моделью КОЛЛИЗИЙ
// (collide_enabled взведён через ctor EPIBTX2): на глубинах depth >=
// collide_from_depth агент занимает уже занятый ресурс без push, со штрафом в score.
// В STEP (persistent_) — owned-инстанс с тем же warm-start, что у флагмана EPIBTX;
// в raw — свежий инстанс. Флагман EPIBTX не трогает (там collide_enabled=false).
class EPIBTX2 final : public Planner {
    Result get_impl(const Request &request) const override {
        if (persistent_) {
            return epibtx2_persistent_round(request, cstate_);
        }
        Result result;
        result.has_horizon = true;
        straple::g_epibtx_debug_tick = request.tick;
        straple::EPIBTX2 solver(request.robots, request.end_time, request.seed,
                                get_config().threads);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(); }, "EPIBTX2 raw horizon");
        return result;
    }
    mutable EpibtxCollidePersistentState cstate_;
};

// EPIBTX_LNS с моделью коллизий EPIBTX2: LNS оптимизирует cur_score (включая
// телескопический штраф коллизий) → throughput + коллизии совместно. STEP
// (persistent_) — owned-инстанс EPIBTX2_LNS с warm-start; raw — свежий.
class EPIBTX2_LNS final : public Planner {
    Result get_impl(const Request &request) const override {
        if (persistent_) {
            return epibtx2_lns_persistent_round(request, cstate_);
        }
        Result result;
        result.has_horizon = true;
        straple::g_epibtx_debug_tick = request.tick;
        straple::EPIBTX2_LNS solver(request.robots, request.end_time, request.seed,
                                    get_config().threads);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "EPIBTX2_LNS raw horizon");
        return result;
    }
    mutable EpibtxCollideLnsPersistentState cstate_;
};

class EPIBTX_LNS final : public Planner {
    Result get_impl(const Request &request) const override {
        if (persistent_) {
            return epibtx_persistent_round(PlannerType::EPIBTX_LNS, request, pstate_);
        }
        Result result;
        result.has_horizon = true;
        const EpibtxSnapshotGuard snapshot_guard(request);
        straple::EPIBTX_LNS solver(request.robots, request.end_time, request.seed, get_config().threads);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "EPIBTX_LNS raw horizon");
        snapshot_guard.finish(solver.get_score(), "EPIBTX_LNS");
        return result;
    }
    mutable EpibtxPersistentState pstate_;
};

// PEPIBTX_LNS — многопоточный EPIBTX: MT-постройка раундами по priority-order до
// сходимости + MT-LNS до end_time (do_lns_phase=true), движок PEPIBTX_LNS2. В STEP
// (persistent_) — owned-инстанс через epibtx_persistent_round; в raw — свежий
// PEPIBTX_LNS2 с set_mt_mode(true). K<=1 → EPIBTX_LNS::solve().
class PEPIBTX_LNS final : public Planner {
    Result get_impl(const Request &request) const override {
        if (persistent_) {
            return epibtx_persistent_round(PlannerType::PEPIBTX_LNS, request, pstate_);
        }
        Result result;
        result.has_horizon = true;
        const EpibtxSnapshotGuard snapshot_guard(request);
        straple::PEPIBTX_LNS2 solver(request.robots, request.end_time, request.seed,
                                      get_config().planner.pepibtx_lns2.threads);
        solver.set_mt_mode(true);
        run_epibt_family_solver(solver, result,
                [](auto &s) { s.solve_mt(); },
                "PEPIBTX_LNS raw horizon");
        snapshot_guard.finish(solver.get_score(), "PEPIBTX_LNS");
        return result;
    }
    mutable EpibtxPersistentState pstate_;
};

// В main_planner-режиме ведёт себя как EPIBTX (inheritance недоступна без per-tick context).
class EPIBTX_MICRO final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::EPIBTX solver(request.robots, request.end_time, request.seed, get_config().threads);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(); }, "EPIBTX_MICRO main raw horizon");
        return result;
    }
};

// В main_planner-режиме = EPIBTX_LNS (single-thread LNS-fallback; реальный
// PEPIBTX_MICRO_LNS гоняется через micro-pipeline executor'а, не этот путь).
class PEPIBTX_MICRO_LNS final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::EPIBTX_LNS solver(request.robots, request.end_time, request.seed, get_config().threads);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "PEPIBTX_MICRO_LNS main raw horizon");
        return result;
    }
};

class EPIBTX_TICK final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::EPIBTX_TICK solver(request.robots, request.end_time, request.seed);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(); s.solve(); }, "EPIBTX_TICK raw horizon");
        return result;
    }
};

class EPIBTX_TICK_LNS final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::EPIBTX_TICK_LNS solver(request.robots, request.end_time, request.seed);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "EPIBTX_TICK_LNS raw horizon");
        return result;
    }
};

// В main_planner-режиме = EPIBTX_TICK.
class EPIBTX_TICK_MICRO final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::EPIBTX_TICK solver(request.robots, request.end_time, request.seed);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(); s.solve(); }, "EPIBTX_TICK_MICRO main raw horizon");
        return result;
    }
};

class MSEPIBTX final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::MSEPIBTX solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(); }, "MSEPIBTX raw horizon");
        return result;
    }
};

class MSEPIBTX_TICK final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::MSEPIBTX_TICK solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(); }, "MSEPIBTX_TICK raw horizon");
        return result;
    }
};

class MSEPIBTX_TICK_LNS final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::MSEPIBTX_TICK_LNS solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "MSEPIBTX_TICK_LNS raw horizon");
        return result;
    }
};

class MSEPIBTX_LNS final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::MSEPIBTX_LNS solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "MSEPIBTX_LNS raw horizon");
        return result;
    }
};

class MSEPIBTX_LNS2 final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::MSEPIBTX_LNS2 solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "MSEPIBTX_LNS2 raw horizon");
        return result;
    }
};

class MSEPIBTX_LNS3 final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::MSEPIBTX_LNS3 solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "MSEPIBTX_LNS3 raw horizon");
        return result;
    }
};

class PMSEPIBTX_LNS final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::PMSEPIBTX_LNS solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "PMSEPIBTX_LNS raw horizon");
        return result;
    }
};

class PMSEPIBTX_LNS2 final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::PMSEPIBTX_LNS2 solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "PMSEPIBTX_LNS2 raw horizon");
        return result;
    }
};

// Использует солвер PMSEPIBTX_LNS3_PORT (см. pmsepibtx_lns3.hpp).
class PMSEPIBTX_LNS3 final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::PMSEPIBTX_LNS3_PORT solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "PMSEPIBTX_LNS3 raw horizon");
        return result;
    }
};

class PMSEPIBTX_LNS4 final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::PMSEPIBTX_LNS4 solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "PMSEPIBTX_LNS4 raw horizon");
        return result;
    }
};

class PMSEPIBTX_LNS5 final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::PMSEPIBTX_LNS5 solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "PMSEPIBTX_LNS5 raw horizon");
        return result;
    }
};

class PMSEPIBTX_LNS6 final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::PMSEPIBTX_LNS6 solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "PMSEPIBTX_LNS6 raw horizon");
        return result;
    }
};

class PMSEPIBTX_LNS7 final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::PMSEPIBTX_LNS7 solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "PMSEPIBTX_LNS7 raw horizon");
        return result;
    }
};

class PMSEPIBTX_LNS8 final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::PMSEPIBTX_LNS8 solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "PMSEPIBTX_LNS8 raw horizon");
        return result;
    }
};

class PMSEPIBTX_LNS9 final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = true;
        straple::PMSEPIBTX_LNS9 solver(request.robots, request.end_time, request.seed, request.min_plan_steps);
        run_epibt_family_solver(solver, result, [](auto &s) { s.solve(0xC0FFEEULL); }, "PMSEPIBTX_LNS9 raw horizon");
        return result;
    }
};

// PIBT: отдаёт single-step actions (не horizon).
class PIBT final : public Planner {
    Result get_impl(const Request &request) const override {
        Result result;
        result.has_horizon = false;
        straple::PIBT solver(request.robots, request.end_time);
        solver.solve();
        result.actions = solver.get_actions();
#if LORR_LOG_LEVEL >= LORR_LVL_DEBUG
        debug_log_straple_actions("PIBT get_actions", result.actions);
#endif
        return result;
    }
};

// PlannerType::DEFAULT — наш солвер не запускается (get_impl — no-op); DEFAULT
// обрабатывается инлайн в plan_paths_impl (пустой план, стартер-кит едет на своём стеке).
class DefaultPlanner final : public Planner {
    Result get_impl(const Request &) const override { return {}; }
};

// Owned-обёртка для типов БЕЗ persistent-reuse (EPIBTX_TICK, MSEPIBTX*, PIBT,
// TICK_*, ...): делегирует свежее конструирование в shared-синглтон get_planner
// (stateless → потокобезопасно). Позволяет make_planner вернуть владеемый
// Planner ЛЮБОГО типа без дублирования 30-кейсного switch'а фабрики.
class FreshDelegatingPlanner final : public Planner {
public:
    explicit FreshDelegatingPlanner(PlannerType planner_type) : planner_type_(planner_type) {}
    Result get_impl(const Request &request) const override {
        return get_planner(planner_type_).get(request);
    }
private:
    PlannerType planner_type_;
};

} // namespace planners

// Единая точка выбора планера по PlannerType. Каждый планер создаётся ОДИН раз
// (function-local static) и переиспользуется на всех plan-call'ах.
const Planner &get_planner(PlannerType pt) {
    switch (pt) {
        case PlannerType::PIBT:              { static const planners::PIBT p;              return p; }
        case PlannerType::EPIBT:             { static const planners::EPIBT p;             return p; }
        case PlannerType::EPIBT_LNS:         { static const planners::EPIBT_LNS p;         return p; }
        case PlannerType::PEPIBT_LNS:        { static const planners::PEPIBT_LNS p;        return p; }
        case PlannerType::EPIBTX:            { static const planners::EPIBTX p;            return p; }
        case PlannerType::EPIBTX_ASTAR:      { static const planners::EPIBTX_ASTAR p;      return p; }
        case PlannerType::EPIBTX2:           { static const planners::EPIBTX2 p;           return p; }
        case PlannerType::EPIBTX2_LNS:       { static const planners::EPIBTX2_LNS p;       return p; }
        case PlannerType::EPIBTX_LNS:        { static const planners::EPIBTX_LNS p;        return p; }
        case PlannerType::PEPIBTX_LNS:       { static const planners::PEPIBTX_LNS p;       return p; }
        case PlannerType::PEPIBTX:           { static const planners::PEPIBTX p;           return p; }
        case PlannerType::EPIBTX_MICRO:      { static const planners::EPIBTX_MICRO p;      return p; }
        case PlannerType::PEPIBTX_MICRO_LNS: { static const planners::PEPIBTX_MICRO_LNS p; return p; }
        case PlannerType::EPIBTX_TICK:       { static const planners::EPIBTX_TICK p;       return p; }
        case PlannerType::EPIBTX_TICK_LNS:   { static const planners::EPIBTX_TICK_LNS p;   return p; }
        case PlannerType::EPIBTX_TICK_MICRO: { static const planners::EPIBTX_TICK_MICRO p; return p; }
        case PlannerType::MSEPIBTX:          { static const planners::MSEPIBTX p;          return p; }
        case PlannerType::MSEPIBTX_TICK:     { static const planners::MSEPIBTX_TICK p;     return p; }
        case PlannerType::MSEPIBTX_TICK_LNS: { static const planners::MSEPIBTX_TICK_LNS p; return p; }
        case PlannerType::MSEPIBTX_LNS:      { static const planners::MSEPIBTX_LNS p;      return p; }
        case PlannerType::MSEPIBTX_LNS2:     { static const planners::MSEPIBTX_LNS2 p;     return p; }
        case PlannerType::MSEPIBTX_LNS3:     { static const planners::MSEPIBTX_LNS3 p;     return p; }
        case PlannerType::PMSEPIBTX_LNS:     { static const planners::PMSEPIBTX_LNS p;     return p; }
        case PlannerType::PMSEPIBTX_LNS2:    { static const planners::PMSEPIBTX_LNS2 p;    return p; }
        case PlannerType::PMSEPIBTX_LNS3:    { static const planners::PMSEPIBTX_LNS3 p;    return p; }
        case PlannerType::PMSEPIBTX_LNS4:    { static const planners::PMSEPIBTX_LNS4 p;    return p; }
        case PlannerType::PMSEPIBTX_LNS5:    { static const planners::PMSEPIBTX_LNS5 p;    return p; }
        case PlannerType::PMSEPIBTX_LNS6:    { static const planners::PMSEPIBTX_LNS6 p;    return p; }
        case PlannerType::PMSEPIBTX_LNS7:    { static const planners::PMSEPIBTX_LNS7 p;    return p; }
        case PlannerType::PMSEPIBTX_LNS8:    { static const planners::PMSEPIBTX_LNS8 p;    return p; }
        case PlannerType::PMSEPIBTX_LNS9:    { static const planners::PMSEPIBTX_LNS9 p;    return p; }
        case PlannerType::DEFAULT:           { static const planners::DefaultPlanner p;    return p; }
        default:
            break;
    }
    static const planners::DefaultPlanner fallback;
    FAILED_ASSERT(200, "get_planner: unreachable planner_type " + planner_type_to_string(pt));
    return fallback;
}

std::unique_ptr<Planner> make_planner(PlannerType pt) {
    // EPIBTX-цепочка → owned persistent-инстанс (clear()-reuse + op_inherit
    // ВНУТРИ get()). Остальные типы → owned-обёртка, делегирующая свежее
    // конструирование в shared-синглтон (без дублирования switch'а фабрики).
    switch (pt) {
        case PlannerType::EPIBTX: {
            auto p = std::make_unique<planners::EPIBTX>();
            p->set_persistent();
            return p;
        }
        case PlannerType::EPIBTX_ASTAR: {
            auto p = std::make_unique<planners::EPIBTX_ASTAR>();
            p->set_persistent();
            return p;
        }
        case PlannerType::EPIBTX2: {
            auto p = std::make_unique<planners::EPIBTX2>();
            p->set_persistent();
            return p;
        }
        case PlannerType::EPIBTX2_LNS: {
            auto p = std::make_unique<planners::EPIBTX2_LNS>();
            p->set_persistent();
            return p;
        }
        case PlannerType::EPIBTX_LNS: {
            auto p = std::make_unique<planners::EPIBTX_LNS>();
            p->set_persistent();
            return p;
        }
        case PlannerType::PEPIBTX_LNS: {
            auto p = std::make_unique<planners::PEPIBTX_LNS>();
            p->set_persistent();
            return p;
        }
        case PlannerType::PEPIBTX: {
            auto p = std::make_unique<planners::PEPIBTX>();
            p->set_persistent();
            return p;
        }
        default:
            return std::make_unique<planners::FreshDelegatingPlanner>(pt);
    }
}

std::vector<std::vector<ActionType>> run_planner_horizon(
        PlannerType planner_type, Robots &robots, TimePoint end_time,
        const std::vector<uint32_t> &seed, uint32_t min_plan_steps, int tick) {
    const Planner::Request request{robots, end_time, seed, min_plan_steps, tick};
    Planner::Result result = get_planner(planner_type).get(request);
    return std::move(result.horizon);
}

const PlannerDispatchMetrics &active_planner_metrics() {
    static const PlannerDispatchMetrics empty;
    switch (get_config().planner.type) {
        case PlannerType::CAUSAL_PIBT:
        case PlannerType::PIBT_TF:
        case PlannerType::TFOG_PIBT:
        case PlannerType::TFOG_EPIBT:
        case PlannerType::TFOG_EPIBTX:
            return empty;
        default:
            return get_planner(get_config().planner.type).get_metrics();
    }
}

void plan_paths_impl(int time_limit_ms, Plan &plan, SharedEnvironment *env) {
    if (env != nullptr) {
        // Снимок task-данных в bridge-кэш — ДО любых early-return (ENABLE-режим
        // выходит отсюда сразу же, но снимок успеет лечь в кэш). См.
        // комментарий к `TaskDataCache` в shared_env_bridge_internal.hpp:
        // executor-side `exec_env` не получает task_pool / curr_task_schedule /
        // goal_locations через `sync_shared_env_executor` (unmodifiable файл),
        // поэтому подкладываем кэш в `next_command_micro_planner`.
        std::lock_guard<std::mutex> guard(task_data_cache_mutex());
        TaskDataCache &cache = get_task_data_cache();
        cache.goal_locations = env->goal_locations;
        cache.curr_task_schedule = env->curr_task_schedule;
        cache.task_pool = env->task_pool;
        cache.num_of_agents = env->num_of_agents;
        cache.valid = true;
    }
    ensure_backend(env);
    // Loud-fail если агент или task оказался вне наибольшей физической
    // компоненты — сигнал, что сценарий некорректен. Агентов проверяем один
    // раз на первом plan-call (в preprocess env->curr_states ещё пуст). Новые
    // задачи раскрываются по ходу (numTasksReveal), поэтому проверяем
    // env->new_tasks на КАЖДОМ plan-call — плохую задачу ловим при появлении.
    if (env != nullptr) {
        static std::atomic<bool> verified_once{false};
        bool expected = false;
        if (verified_once.compare_exchange_strong(expected, true)) {
            verify_agents_connected(*env);
        }
        verify_new_tasks_connected(*env);
    }
    if (env == nullptr) {
        return;
    }
    const int min_plan_steps = compute_min_plan_steps(env);

    if (backend_straple_stub) {
        plan.actions.assign(static_cast<size_t>(env->num_of_agents), {});
        std::vector<::Action> lo_actions(static_cast<size_t>(env->num_of_agents), W);
        fill_plan_with_waits_after_first(lo_actions, min_plan_steps, plan, env->num_of_agents);
        return;
    }

    // PlannerMode::STEP / PlannerMode::TICK: главный planner здесь не работает —
    // вызовы планировщика выполняет executor (раз в action_cost тиков для STEP,
    // каждый тик для TICK). plan.actions остаётся пустым; staged_actions пишутся
    // напрямую через side-channel (g_simulator_staged_ptr). См.
    // solution/src/executor/executor_dispatch.cpp::next_command_step_planner /
    // next_command_micro_planner. PlannerMode::DEFAULT — стандартный путь ниже.
    //
    // Setup, который мы НЕ пропускаем: ensure_backend() уже вызван выше; sync_hm_targets
    // зовётся внутри Executor::next_command в ту же стадию (ленивая HM сама достроит
    // отсутствующие target-row при первом get()).
    if (get_config().planner.mode != PlannerMode::DEFAULT) {
        (void)time_limit_ms;
        plan.actions.assign(static_cast<size_t>(env->num_of_agents), {});
        return;
    }

    static int s_plan_seq = 0;
    const int bridge_plan_idx = ++s_plan_seq;
    log_curr_vs_system_if_debug(env);
    std::vector<::State> phy_snap;
    copy_planning_snapshot(env, phy_snap);
    const int elapsed = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time)
                    .count());
    int lim = time_limit_ms - elapsed - ::DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    if (lim < 1) {
        lim = 1;
    }
    const TimePoint end_time = env->plan_start_time + std::chrono::milliseconds(lim);

    const PlannerType pt = get_config().planner.type;
    if (pt == PlannerType::CAUSAL_PIBT || pt == PlannerType::PIBT_TF) {
        plan_paths_causal(env, plan, end_time, phy_snap, min_plan_steps, bridge_plan_idx);
    } else if (pt == PlannerType::TFOG_PIBT) {
        plan_paths_tfog_pibt(env, plan, end_time, phy_snap, min_plan_steps, bridge_plan_idx);
    } else if (pt == PlannerType::TFOG_EPIBT) {
        plan_paths_tfog_epibt(env, plan, end_time, phy_snap, min_plan_steps, bridge_plan_idx);
    } else if (pt == PlannerType::TFOG_EPIBTX) {
        plan_paths_tfog_epibtx(env, plan, end_time, phy_snap, min_plan_steps, bridge_plan_idx);
    } else if (pt != PlannerType::DEFAULT) {
        plan_paths_epibt_family(env, plan, end_time, phy_snap, min_plan_steps, bridge_plan_idx,
                get_planner(pt));
    } else {
        plan.actions.assign(static_cast<size_t>(env->num_of_agents), {});
    }
}


} // namespace straple::bridge::detail
