#include <planner/tfog_pibt/planner.hpp>

#include <planner/tfog_pibt/flow.hpp>
#include <planner/tfog_pibt/grid.hpp>
#include <planner/tfog_pibt/pibt.hpp>
#include <planner/tfog_pibt/search.hpp>
#include <planner/tfog_pibt/target_distance.hpp>
#include <utils/assert.hpp>

#include <algorithm>
#include <chrono>


namespace straple {

using namespace tfog_pibt;

namespace {

constexpr int kFlowReserveMs = 5;
constexpr int kPibtReserveMs = 3;
constexpr int kFlowFractionPercent = 70;

bool path_targets_goal(const Path &path, int goal) {
    if (path.empty()) {
        return false;
    }
    return path.back() == goal;
}

void rebuild_initial_path(const Environment *env, const AdjacencyList &adjacency,
                          std::vector<EdgeFlow> &flow, NodePool &pool,
                          int start, int goal, Path &path, PathDistanceTable &path_dist) {
    if (!path.empty()) {
        remove_flow_for_path(flow, path, env->cols);
        path.clear();
    }
    if (replan_one_agent(env, adjacency, flow, pool, start, goal, path, path_dist)) {
        return;
    }
    path.assign(1, start);
    path_dist.rebuild_from_path(env, path);
}

}// namespace

void TfogPibtPlanner::initialize(Environment *env) {
    if (started_) {
        return;
    }
    started_ = true;

    build_adjacency(env, adjacency_);
    flow_.assign(env->map.size(), EdgeFlow{});
    trajectories_.assign(env->num_of_agents, {});
    path_dists_.assign(env->num_of_agents, PathDistanceTable{});
    fw_metrics_.assign(env->num_of_agents, DeviationMetric{});
    tasks_.assign(env->num_of_agents, -1);
    dummy_goals_.assign(env->num_of_agents, -1);

    base_priority_.assign(env->num_of_agents, 0.0);
    priority_.assign(env->num_of_agents, 0.0);

    prev_states_.assign(env->num_of_agents, State{});
    next_states_.assign(env->num_of_agents, State{});
    decision_.assign(env->map.size(), -1);
    prev_decision_.assign(env->map.size(), -1);
    occupied_.assign(env->map.size(), false);
    committed_.assign(env->num_of_agents, CommittedMove{-1, DONE});
    forward_checked_.assign(env->num_of_agents, false);
    require_replan_.assign(env->num_of_agents, false);

    agent_order_.assign(env->num_of_agents, 0);
    for (int i = 0; i < env->num_of_agents; i++) {
        agent_order_[static_cast<size_t>(i)] = i;
    }

    node_pool_.reserve_for_map(static_cast<int>(env->map.size()));

    // Один раз построить loc → graph_node cache для hm_distance.
    // Карта/граф статичны в прогоне, поэтому делаем это в initialize, а не в plan().
    prime_graph_node_cache();

    rng_.seed(0u);
    std::shuffle(agent_order_.begin(), agent_order_.end(), rng_);
    const double scale = static_cast<double>(env->num_of_agents + 1);
    for (int rank = 0; rank < env->num_of_agents; rank++) {
        const int agent = agent_order_[static_cast<size_t>(rank)];
        base_priority_[static_cast<size_t>(agent)] =
                static_cast<double>(env->num_of_agents - rank) / scale;
    }
    priority_ = base_priority_;
}

void TfogPibtPlanner::refresh_guide_paths(Environment *env, TimePoint flow_deadline) {
    for (int agent = 0; agent < env->num_of_agents; agent++) {
        if (std::chrono::steady_clock::now() >= flow_deadline) {
            break;
        }
        if (!require_replan_[static_cast<size_t>(agent)]) {
            continue;
        }
        const int start = env->curr_states[static_cast<size_t>(agent)].location;
        const int goal = tasks_[static_cast<size_t>(agent)];
        rebuild_initial_path(env, adjacency_, flow_, node_pool_,
                             start, goal,
                             trajectories_[static_cast<size_t>(agent)],
                             path_dists_[static_cast<size_t>(agent)]);
        // Initial replan тоже отмечаем — иначе FW на стартовом такте отсортирует
        // агентов только по random_key и потеряет диверсификацию replan-порядка.
        fw_metrics_[static_cast<size_t>(agent)].last_replan_t = env->curr_timestep;
    }

    if (std::chrono::steady_clock::now() >= flow_deadline) {
        return;
    }
    run_frank_wolfe(env, adjacency_, flow_, trajectories_, path_dists_,
                    fw_metrics_, tasks_, node_pool_, rng_, flow_deadline);
}

void TfogPibtPlanner::run_pibt_step(Environment *env) {
    std::sort(agent_order_.begin(), agent_order_.end(),
              [this](int a, int b) {
                  return priority_[static_cast<size_t>(a)] >
                         priority_[static_cast<size_t>(b)];
              });

    PibtContext ctx;
    ctx.env = env;
    ctx.adjacency = &adjacency_;
    ctx.path_dists = &path_dists_;
    ctx.tasks = &tasks_;
    ctx.prev_states = &prev_states_;
    ctx.next_states = &next_states_;
    ctx.prev_decision = &prev_decision_;
    ctx.decision = &decision_;
    ctx.occupied = &occupied_;
    ctx.rng = &rng_;

    for (int agent: agent_order_) {
        if (committed_[static_cast<size_t>(agent)].state == NOT_DONE) {
            continue;
        }
        if (next_states_[static_cast<size_t>(agent)].location == -1) {
            run_causal_pibt(ctx, agent, -1);
        }
    }
}

void TfogPibtPlanner::emit_actions(Environment *env, std::vector<ActionType> &actions) {
    actions.assign(env->num_of_agents, ActionType::WAIT);
    std::fill(forward_checked_.begin(), forward_checked_.end(), false);

    for (int agent: agent_order_) {
        const int next_loc = next_states_[static_cast<size_t>(agent)].location;
        if (next_loc != -1) {
            decision_[static_cast<size_t>(next_loc)] = -1;
        }
        // Помечаем committed=NOT_DONE только если это действительно ход на
        // другую клетку. WAIT-on-self не нужно проводить через DCR-машину —
        // на следующем такте prev==commit и так бы транслировался обратно в DONE.
        const int prev_loc = prev_states_[static_cast<size_t>(agent)].location;
        if (next_loc >= 0 && next_loc != prev_loc) {
            committed_[static_cast<size_t>(agent)] = CommittedMove{next_loc, NOT_DONE};
        }
        actions[static_cast<size_t>(agent)] =
                derive_action(prev_states_[static_cast<size_t>(agent)],
                              committed_[static_cast<size_t>(agent)].location, env->cols);
    }

    for (int agent = 0; agent < env->num_of_agents; agent++) {
        if (forward_checked_[static_cast<size_t>(agent)]) {
            continue;
        }
        if (actions[static_cast<size_t>(agent)] != ActionType::FORWARD) {
            continue;
        }
        propagate_forward_check(agent, forward_checked_, committed_, actions, prev_decision_);
    }
}

namespace {

// Симулировать одно действие агента (не трогая map). Используется для
// внутреннего rollout между PIBT-итерациями: location обновляется по FW
// (если ориентация совпадает с направлением), orientation крутится под
// CR/CCR; W оставляет state нетронутым. timestep инкрементится на shared
// уровне в simulate_one_step.
State rollout_state(const State &before, ActionType action, int cols,
                    const std::vector<int> &map) {
    State after = before;
    if (action == ActionType::ROTATE) {
        after.orientation = (before.orientation + 1) % 4;
        return after;
    }
    if (action == ActionType::COUNTER_ROTATE) {
        after.orientation = (before.orientation + 3) % 4;
        return after;
    }
    if (action != ActionType::FORWARD) {
        return after;
    }
    int delta = 0;
    switch (before.orientation) {
        case 0: delta = 1; break;
        case 1: delta = cols; break;
        case 2: delta = -1; break;
        case 3: delta = -cols; break;
        default: return after;
    }
    const int next = before.location + delta;
    if (next < 0 || next >= static_cast<int>(map.size())) {
        return after;
    }
    if (map[static_cast<size_t>(next)] != 0) {
        return after;// упёрлись в стену — остаёмся
    }
    after.location = next;
    return after;
}

}// namespace

void TfogPibtPlanner::setup_episode_state(Environment *env) {
    // На стартовом такте симуляции (не первого rollout-шага) фиксируем
    // dummy goals = текущая локация, чтобы агент без задачи стоял там же.
    if (env->curr_timestep == 0) {
        for (int agent = 0; agent < env->num_of_agents; agent++) {
            dummy_goals_[static_cast<size_t>(agent)] =
                    env->curr_states[static_cast<size_t>(agent)].location;
        }
    }
    // priority_/tasks_/require_replan_ обновляем, но БЕЗ сбрасывания
    // decision_/prev_decision_/occupied_ — это сделает refresh_step_state
    // на каждом шаге.
    for (int agent = 0; agent < env->num_of_agents; agent++) {
        const State &curr = env->curr_states[static_cast<size_t>(agent)];
        const std::vector<int> &goals = env->goal_locations[static_cast<size_t>(agent)];
        if (goals.empty()) {
            tasks_[static_cast<size_t>(agent)] = dummy_goals_[static_cast<size_t>(agent)];
            priority_[static_cast<size_t>(agent)] = base_priority_[static_cast<size_t>(agent)];
        } else {
            tasks_[static_cast<size_t>(agent)] = goals.front();
        }
        const int goal = tasks_[static_cast<size_t>(agent)];
        const Path &existing_path = trajectories_[static_cast<size_t>(agent)];
        require_replan_[static_cast<size_t>(agent)] = !path_targets_goal(existing_path, goal);

        if (require_replan_[static_cast<size_t>(agent)]) {
            priority_[static_cast<size_t>(agent)] = base_priority_[static_cast<size_t>(agent)];
        } else if (!goals.empty()) {
            priority_[static_cast<size_t>(agent)] += 1.0;
        }

        if (!goals.empty() && adjacency_[static_cast<size_t>(curr.location)].size() == 1) {
            priority_[static_cast<size_t>(agent)] += 10.0;
        }

        // Reset committed на старте каждого вызова plan_multi_step: предыдущий
        // tick (другой call) уже исполнен, новые decisions делаем с нуля.
        committed_[static_cast<size_t>(agent)] = CommittedMove{curr.location, DONE};
    }
}

void TfogPibtPlanner::refresh_step_state(Environment *env) {
    decision_.assign(env->map.size(), -1);
    prev_decision_.assign(env->map.size(), -1);
    std::fill(occupied_.begin(), occupied_.end(), false);

    for (int agent = 0; agent < env->num_of_agents; agent++) {
        const State &curr = env->curr_states[static_cast<size_t>(agent)];
        ASSERT(curr.location >= 0 && curr.location < static_cast<int>(env->map.size()),
               320, "tfog_pibt: agent location out of range in multi-step refresh");

        prev_states_[static_cast<size_t>(agent)] = curr;
        next_states_[static_cast<size_t>(agent)] = State{};
        prev_decision_[static_cast<size_t>(curr.location)] = agent;

        CommittedMove &commit = committed_[static_cast<size_t>(agent)];
        // Если на прошлой итерации rollout агент уже добрался до commit.location,
        // снимаем NOT_DONE-флаг — следующий PIBT-шаг свободно выберет новый ход.
        if (curr.location == commit.location) {
            commit.state = DONE;
        }
        if (commit.state == NOT_DONE) {
            decision_[static_cast<size_t>(commit.location)] = agent;
            next_states_[static_cast<size_t>(agent)] = State(commit.location, -1, -1);
        }
    }
}

void TfogPibtPlanner::simulate_one_step(Environment *env, const std::vector<ActionType> &one_step) {
    for (int agent = 0; agent < env->num_of_agents; agent++) {
        State &state = env->curr_states[static_cast<size_t>(agent)];
        state = rollout_state(state, one_step[static_cast<size_t>(agent)], env->cols, env->map);
        state.timestep += 1;
    }
    env->curr_timestep += 1;
}

void TfogPibtPlanner::get_deviations(Environment *env, std::vector<int> &out) {
    out.assign(static_cast<size_t>(env->num_of_agents), 0);
    for (int i = 0; i < env->num_of_agents; i++) {
        const size_t ui = static_cast<size_t>(i);
        if (path_dists_[ui].empty() || trajectories_[ui].empty()) {
            continue;
        }
        const int loc = env->curr_states[ui].location;
        if (loc < 0 || loc >= static_cast<int>(env->map.size())) {
            continue;
        }
        const std::pair<int, int> dists = path_dists_[ui].probe(adjacency_, loc);
        if (dists.first < kInfDistance) {
            out[ui] = dists.first;
        }
    }
}

void TfogPibtPlanner::refresh_traffic_flow(TimePoint deadline, Environment *env) {
    // setup один раз на вызов: tasks/dummy_goals/priorities/committed reset.
    setup_episode_state(env);

    const TimePoint now = std::chrono::steady_clock::now();
    TimePoint flow_deadline = now;
    if (deadline > now) {
        const auto budget_total = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
        // Полный бюджет под Frank-Wolfe: PIBT не запускается, оставляем
        // только маленькую константу под caller'а.
        const long flow_share = budget_total - kFlowReserveMs;
        if (flow_share > 0) {
            flow_deadline = now + std::chrono::milliseconds(flow_share);
        }
    }
    refresh_guide_paths(env, flow_deadline);
}

void TfogPibtPlanner::plan_multi_step(TimePoint deadline,
                                       std::vector<std::vector<ActionType>> &horizon,
                                       Environment *env,
                                       int num_steps) {
    horizon.assign(static_cast<size_t>(env->num_of_agents), {});
    if (num_steps <= 0) {
        return;
    }

    const TimePoint now = std::chrono::steady_clock::now();
    TimePoint flow_deadline = now;
    if (deadline > now) {
        const auto budget_total = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
        const long flow_share = budget_total * kFlowFractionPercent / 100
                                 - kFlowReserveMs - (kPibtReserveMs * num_steps);
        if (flow_share > 0) {
            flow_deadline = now + std::chrono::milliseconds(flow_share);
        }
    }

    // Один setup на эпизод (приоритеты, tasks, dummy goals, committed reset).
    setup_episode_state(env);

    // Один проход по replan + Frank-Wolfe — до старта rollout.
    refresh_guide_paths(env, flow_deadline);

    // Снимок env-состояния, чтобы откатить после rollout.
    const std::vector<State> backup_states = env->curr_states;
    const int backup_timestep = env->curr_timestep;
    const std::vector<CommittedMove> backup_committed = committed_;

    std::vector<ActionType> step_actions;
    for (int step = 0; step < num_steps; step++) {
        // На step==0 PIBT выполняем всегда: гарантируем хотя бы один реальный
        // ход, даже если глобальный deadline уже прошёл.
        if (step > 0 && std::chrono::steady_clock::now() >= deadline) {
            for (int agent = 0; agent < env->num_of_agents; agent++) {
                horizon[static_cast<size_t>(agent)].push_back(ActionType::WAIT);
            }
            continue;
        }
        refresh_step_state(env);
        run_pibt_step(env);
        emit_actions(env, step_actions);
        for (int agent = 0; agent < env->num_of_agents; agent++) {
            horizon[static_cast<size_t>(agent)].push_back(step_actions[static_cast<size_t>(agent)]);
        }
        simulate_one_step(env, step_actions);
    }

    // Восстановить env: будет настоящий tick simulator'а из CompetitionSystem.
    env->curr_states = backup_states;
    env->curr_timestep = backup_timestep;
    committed_ = backup_committed;
}

}// namespace straple
