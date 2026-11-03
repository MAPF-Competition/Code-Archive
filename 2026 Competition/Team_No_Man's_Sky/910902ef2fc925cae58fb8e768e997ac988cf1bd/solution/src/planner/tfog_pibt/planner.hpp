#pragma once

#include <environment/action_model.hpp>
#include <environment/environment.hpp>
#include <planner/tfog_pibt/node_pool.hpp>
#include <planner/tfog_pibt/path_distance.hpp>
#include <planner/tfog_pibt/types.hpp>
#include <utils/time.hpp>

#include <random>
#include <vector>


namespace straple {

// Traffic-Flow-Optimized Guided PIBT (Chen et al., AAAI'24).
//
// Two-layer pipeline:
//   * глобальная: для каждого агента считаем guide-path traffic-aware A*-ом,
//     потом гоняем Frank-Wolfe replan, чтобы выровнять загрузку рёбер по карте;
//   * локальная: на каждом такте — Causal PIBT с backtracking, эвристика
//     ходов = distance-to-(guide path) с фоллбэком на HM-дистанцию до цели.
//
// HM (solution/src/environment/heuristic_matrix.hpp) используется как точная
// distance-эвристика; собственный lazy-BFS heuristic table убран — HM умеет
// то же самое, плюс параллельный pre-build и Lazy-режим для огромных карт.
class TfogPibtPlanner {
public:
    void initialize(Environment *env);

    // Multi-step rollout: prepare → refresh-guide-paths → num_steps итераций
    // PIBT с внутренней симуляцией env->curr_states. Возвращает горизонт
    // `horizon[agent][step]` без WAIT-padding'а, чтобы исполнитель мог
    // воспользоваться всеми min_plan_steps шагами (а не первым с хвостом
    // wait'ов). curr_timestep / curr_states восстанавливаются в исходное
    // состояние перед возвратом.
    void plan_multi_step(TimePoint deadline,
                         std::vector<std::vector<ActionType>> &horizon,
                         Environment *env,
                         int num_steps);

    // Публичная "TFO часть" — setup state + per-agent A* replan + Frank-Wolfe.
    // Используется TFOG_EPIBT-обёрткой (см. plan_paths_tfog_epibt в bridge):
    // прогоняется до запуска EPIBT-solver'а, чтобы guide paths и flow-таблица
    // были актуальны. Сам по себе не выдаёт actions — это setup-only entry.
    void refresh_traffic_flow(TimePoint deadline, Environment *env);

    // Заполняет out[agent] = текущий deviation от guide path (BFS-distance
    // от env->curr_states[agent].location до ближайшей точки trajectories_[agent]).
    // Используется TFOG_EPIBT для priority-boost агентов, отклонившихся от
    // traffic-aware маршрута. Размер out выставляется в env->num_of_agents.
    // Если у агента нет guide path или path_dist пуст — out[agent] = 0.
    void get_deviations(Environment *env, std::vector<int> &out);

private:
    bool started_ = false;

    tfog_pibt::AdjacencyList adjacency_;
    std::vector<tfog_pibt::EdgeFlow> flow_;
    std::vector<tfog_pibt::Path> trajectories_;
    std::vector<tfog_pibt::PathDistanceTable> path_dists_;
    std::vector<tfog_pibt::DeviationMetric> fw_metrics_;
    std::vector<int> tasks_;
    std::vector<int> dummy_goals_;

    // Базовый приоритет PIBT (set один раз в initialize); сам PIBT
    // на каждом такте читает priority_, его правит setup_episode_state
    // (reset на смене цели, +1 за активность, +10 за dead-end).
    std::vector<double> base_priority_;
    std::vector<double> priority_;

    std::vector<State> prev_states_;
    std::vector<State> next_states_;
    std::vector<int> decision_;
    std::vector<int> prev_decision_;
    std::vector<bool> occupied_;
    std::vector<tfog_pibt::CommittedMove> committed_;
    std::vector<bool> forward_checked_;
    std::vector<bool> require_replan_;
    std::vector<int> agent_order_;

    tfog_pibt::NodePool node_pool_;
    std::mt19937 rng_;

    void refresh_guide_paths(Environment *env, TimePoint flow_deadline);
    void run_pibt_step(Environment *env);
    void emit_actions(Environment *env, std::vector<ActionType> &actions);

    // Multi-step helpers: setup один раз в начале plan_multi_step, refresh
    // на каждой step>0 итерации (setup не сбрасывает priorities/dummy_goals —
    // те уже зафиксированы при первом проходе).
    void setup_episode_state(Environment *env);
    void refresh_step_state(Environment *env);
    void simulate_one_step(Environment *env, const std::vector<ActionType> &one_step);
};

} // namespace straple
