#include <planner/msepibtx/msepibtx.hpp>

#include <environment/dynamic_graph_guidance.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/position.hpp>
#include <planner/epibt/deadlock_force_rotate.hpp>
#include <planner/epibt/operations_map.hpp>
#include <planner/msepibtx/traffic_counter.hpp>
#include <planner/traffic_flow/traffic_flow.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numeric>
#include <string>


namespace straple {
namespace {

[[nodiscard]] bool opsel_stats_enabled() {
    static bool inited = false;
    static bool enabled = false;
    if (!inited) {
        inited = true;
        const char *p = std::getenv("LORR_STRAPLE_OP_SELECT_STATS");
        enabled = (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
    }
    return enabled;
}

void log_opsel_stats_if_enabled(uint64_t run_considered, uint64_t run_accepted, uint64_t run_multi_skip) {
    if (!opsel_stats_enabled()) {
        return;
    }

    static uint64_t cum_considered = 0;
    static uint64_t cum_accepted = 0;
    static uint64_t cum_multi_skip = 0;

    cum_considered += run_considered;
    cum_accepted += run_accepted;
    cum_multi_skip += run_multi_skip;

    const double run_avg = (run_accepted > 0) ? static_cast<double>(run_considered) / static_cast<double>(run_accepted) : 0.0;
    const double run_skip_rate =
            (run_considered > 0) ? static_cast<double>(run_multi_skip) / static_cast<double>(run_considered) : 0.0;
    const double cum_avg = (cum_accepted > 0) ? static_cast<double>(cum_considered) / static_cast<double>(cum_accepted) : 0.0;
    const double cum_skip_rate =
            (cum_considered > 0) ? static_cast<double>(cum_multi_skip) / static_cast<double>(cum_considered) : 0.0;

    LOG(PLAN, DEBUG, "[straple_opsel_stats] planner=MSEPIBTX",
        " run_considered=", run_considered,
        " run_accepted=", run_accepted,
        " run_multi_conflict_skip=", run_multi_skip,
        " run_avg_considered_per_accept=", run_avg,
        " run_multi_conflict_skip_rate=", run_skip_rate,
        " cum_considered=", cum_considered,
        " cum_accepted=", cum_accepted,
        " cum_multi_conflict_skip=", cum_multi_skip,
        " cum_avg_considered_per_accept=", cum_avg,
        " cum_multi_conflict_skip_rate=", cum_skip_rate);
}

} // namespace

bool MSEPIBTX::primitive_lock_allows(const Agent &robot, uint32_t desired) {
    const auto &op = get_operations()[desired];
    if (op.empty()) {
        return false;
    }
    const ActionType first = op[0];
    if (!robot.in_forward_primitive() &&
        !robot.in_clockwise_rotation_primitive() &&
        !robot.in_counter_rotation_primitive()) {
        return true;
    }
    if (robot.in_forward_primitive()) {
        return first == ActionType::FORWARD;
    }
    if (robot.in_clockwise_rotation_primitive()) {
        return first == ActionType::ROTATE;
    }
    return first == ActionType::COUNTER_ROTATE;
}

bool MSEPIBTX::validate_path(uint32_t r, uint32_t desired, uint32_t step) const {
    ASSERT(r < robots.size(), 410, "invalid r");
    ASSERT(desired < get_operations().size(), 411, "invalid desired");
    ASSERT(step < min_plan_steps, 442, "invalid step");
    const uint32_t node = concept_node[r][step];
    return oneshot_poses_path(node, desired)[0] > 0;
}

uint32_t MSEPIBTX::get_used(uint32_t r, uint32_t step) const {
    ASSERT(step < min_plan_steps, 412, "invalid step");

    uint32_t answer = static_cast<uint32_t>(-1);

    const uint32_t desired = desired_op[r][step];
    const uint32_t start_node = concept_node[r][step];
    const auto &op = get_operations()[desired];
    const auto &nodes_path = oneshot_nodes_path(start_node, desired);
    const auto &poses_path = oneshot_poses_path(start_node, desired);

    const uint32_t op_len = get_config().planner.epibt.depth;
    const uint32_t reservation_horizon = static_cast<uint32_t>(used_pos[0].size());

    uint32_t prev_node = start_node;

    for (uint32_t depth = 0; depth < op_len; depth++) {
        const uint32_t plan_step = step + depth;
        if (plan_step >= reservation_horizon) {
            break;
        }
        const uint32_t to_pos = poses_path[depth];
        const uint32_t to_node = nodes_path[depth];

        if (to_pos != 0 && used_pos[to_pos][plan_step] != static_cast<uint32_t>(-1)) {
            const uint32_t other = used_pos[to_pos][plan_step];
            if (other != r) {
                if (answer == static_cast<uint32_t>(-1)) {
                    answer = other;
                } else if (answer != other) {
                    return static_cast<uint32_t>(-2);
                }
            }
        }

        if (op[depth] == ActionType::FORWARD) {
            const std::array<uint32_t, 6> &dir_edges = get_graph().get_forward_edges(prev_node);
            for (const uint32_t edge_id: dir_edges) {
                if (edge_id == 0) {
                    continue;
                }
                if (used_edge[edge_id][plan_step] != static_cast<uint32_t>(-1)) {
                    const uint32_t other = used_edge[edge_id][plan_step];
                    if (other != r) {
                        if (answer == static_cast<uint32_t>(-1)) {
                            answer = other;
                        } else if (answer != other) {
                            return static_cast<uint32_t>(-2);
                        }
                    }
                }
            }
        }

        prev_node = to_node;
    }
    return answer;
}

int64_t MSEPIBTX::get_smart_dist_IMPL(uint32_t r, uint32_t desired, uint32_t step) const {
    if (robots[r].is_disable()) {
        return desired;
    }

    const auto &path = oneshot_nodes_path(concept_node[r][step], desired);

    // Используем динамическую цель из concept_target — она автоматически
    // сдвигается на следующий waypoint, если в tail-phase предыдущего шага
    // агент дошёл до текущей цели. Для агентов без targets это всегда
    // robots[r].target (так инициализирован concept_target в ctor).
    const uint32_t target = concept_target[r][step];

    const uint32_t epibt_depth = get_config().planner.epibt.depth;

    int64_t dist = get_hm().get(path.back(), target);

    // TFLOW «replace HM mode»: подменяем baseline HM на path-aware ribbon-distance
    // через ближайший cell paths_[r]. Аналог DefaultPlanner::get_dist_2_path
    // (Chen AAAI'24). Полная замена (не min): иначе у разных end_node разная
    // шкала (одни — baseline, другие — via_path) и priority sort
    // непредсказуемо нарушается. Если via_path не доступен (path пустой /
    // target unreachable) — fallback на baseline HM.
    //
    // WARNING: optimization работает на warehouse-like open-area maps
    // (fulfill-B +3.2% над baseline на 10K-смоке с
    // LAMBDA=0.1, OFF_PATH=0, PREFIX=500, MULTIPLICATIVE_COST=1,
    // USE_HM_HEURISTIC=1, ITER=1, DEADLINE=500ms). Регрессирует на room-A
    // (−60%) и room-B (−38%) и maze-B (−28%). Поэтому tflow_replace_hm
    // **default false** в kDefaults — активируется только через env-флаги
    // для целевых deployments (warehouse).
    if (get_config().planner.epibt.tflow_replace_hm) {
        const TrafficFlow &tflow = get_traffic_flow();
        if (tflow.is_ready()) {
            const uint32_t via_path = tflow.get_dist_via_path(r, path.back(), target);
            if (via_path != HeuristicMatrix::kInvalidDist) {
                dist = static_cast<int64_t>(via_path);
            }
        }
    }

    dist += epibt_depth;
    for (uint32_t d = 0; d < epibt_depth; d++) {
        if (get_graph().get_pos(path[d]).get_pos() == target) {
            dist = d;
            break;
        }
    }

    // GG-weighted addend: учитывает вес действий operation, чтобы
    // приоритизировать ходы по snake-flow GG. Агрегатор управляется
    // op_weight_agg (SUM/AVG/MAX/FIRST/LAST/DISCOUNTED). Активно при
    // op_weight_lambda > 0; при λ = 0 поведение совпадает с baseline.
    const auto &cfg_epibt = get_config().planner.epibt;
    const double op_weight_lambda = cfg_epibt.op_weight_lambda;
    if (op_weight_lambda > 0.0) {
        const auto &op = get_operations()[desired];
        const config::OpWeightAggType agg = cfg_epibt.op_weight_agg;
        const uint32_t loop_len = std::min<uint32_t>(epibt_depth, static_cast<uint32_t>(op.size()));

        double weight_agg = 0.0;
        uint32_t prev_node = concept_node[r][step];

        switch (agg) {
            case config::OpWeightAggType::SUM:
            case config::OpWeightAggType::AVG: {
                int64_t sum = 0;
                for (uint32_t d = 0; d < loop_len; d++) {
                    sum += static_cast<int64_t>(get_graph().get_weight(
                            prev_node, static_cast<uint32_t>(op[d])));
                    prev_node = path[d];
                }
                weight_agg = static_cast<double>(sum);
                if (agg == config::OpWeightAggType::AVG && loop_len > 0) {
                    weight_agg /= static_cast<double>(loop_len);
                }
                break;
            }
            case config::OpWeightAggType::MAX: {
                uint32_t max_w = 0;
                for (uint32_t d = 0; d < loop_len; d++) {
                    const uint32_t w = get_graph().get_weight(
                            prev_node, static_cast<uint32_t>(op[d]));
                    if (w > max_w) {
                        max_w = w;
                    }
                    prev_node = path[d];
                }
                weight_agg = static_cast<double>(max_w);
                break;
            }
            case config::OpWeightAggType::FIRST: {
                if (loop_len > 0) {
                    weight_agg = static_cast<double>(get_graph().get_weight(
                            prev_node, static_cast<uint32_t>(op[0])));
                }
                break;
            }
            case config::OpWeightAggType::LAST: {
                for (uint32_t d = 0; d < loop_len; d++) {
                    if (d + 1 == loop_len) {
                        weight_agg = static_cast<double>(get_graph().get_weight(
                                prev_node, static_cast<uint32_t>(op[d])));
                    }
                    prev_node = path[d];
                }
                break;
            }
            case config::OpWeightAggType::DISCOUNTED: {
                const double gamma = cfg_epibt.op_weight_gamma;
                double gamma_pow = 1.0;
                double sum = 0.0;
                for (uint32_t d = 0; d < loop_len; d++) {
                    const uint32_t w = get_graph().get_weight(
                            prev_node, static_cast<uint32_t>(op[d]));
                    sum += gamma_pow * static_cast<double>(w);
                    gamma_pow *= gamma;
                    prev_node = path[d];
                }
                weight_agg = sum;
                break;
            }
            default: {
                break;
            }
        }
        dist += static_cast<int64_t>(op_weight_lambda * weight_agg);
    }

    // ── Dynamic GG (направленный LTM/contraflow-слой) — зеркало EPIBTX-блока
    // (epibtx_score.cpp), prev_node из concept_node. λ/scale запечены в таблицу
    // на worker'е; все dyn_gg-λ = 0 (default) → блок пропущен → байт-в-байт.
    {
        const auto &cfg_dyn_gg = get_config().planner.epibtx;
        const bool dyn_gg_on = (cfg_dyn_gg.dyn_gg_usage_lambda > 0.0
                                || cfg_dyn_gg.dyn_gg_contra_lambda > 0.0
                                || cfg_dyn_gg.dyn_gg_anticipatory_lambda > 0.0)
                && get_map_type() != MapType::IRON_HARVEST
                && (!cfg_dyn_gg.dyn_gg_random_only || get_map_type() == MapType::RANDOM
                    || (cfg_dyn_gg.dyn_gg_warehouse
                        && get_map_type() == MapType::WAREHOUSE));
        if (dyn_gg_on && get_dynamic_gg().ready()) {
            const DynamicGraphGuidance &dyn_gg = get_dynamic_gg();
            const auto &op = get_operations()[desired];
            const uint32_t loop_len =
                    std::min<uint32_t>(epibt_depth, static_cast<uint32_t>(op.size()));
            uint32_t prev_node = concept_node[r][step];
            uint64_t flow_penalty = 0;
            for (uint32_t d = 0; d < loop_len; d++) {
                if (op[d] == ActionType::FORWARD) {
                    const Position from = get_graph().get_pos(prev_node);
                    flow_penalty += dyn_gg.penalty(from.get_pos(), from.get_dir());
                }
                prev_node = path[d];
            }
            dist += static_cast<int64_t>(flow_penalty);
        }
    }

    // Traffic-based congestion penalty: штраф за вход в cells с высоким
    // traffic counter'ом (HEADON: counter-flow на cell, TRAIL: тот же
    // flow, BOTH: оба). Активно при traffic_lambda > 0.
    const double traffic_lambda = cfg_epibt.traffic_lambda;
    if (traffic_lambda > 0.0) {
        const auto &op = get_operations()[desired];
        const uint32_t loop_len = std::min<uint32_t>(epibt_depth, static_cast<uint32_t>(op.size()));
        const config::TrafficMode mode = cfg_epibt.traffic_mode;

        const TrafficCounter &tc = TrafficCounter::instance();
        double traffic_sum = 0.0;
        uint32_t prev_node = concept_node[r][step];

        for (uint32_t d = 0; d < loop_len; d++) {
            const Position p = get_graph().get_pos(prev_node);
            const uint32_t pos = p.get_pos();
            const uint32_t dir = p.get_dir();

            if (mode == config::TrafficMode::HEADON || mode == config::TrafficMode::BOTH) {
                // Penalty за вход в cell где идут counter-flow (dir XOR 2).
                // Counter-flow поднимает headon-конфликт.
                const uint32_t opposite_dir = dir ^ 2u;
                traffic_sum += tc.read(pos, opposite_dir);
            }
            if (mode == config::TrafficMode::TRAIL || mode == config::TrafficMode::BOTH) {
                // Penalty за trail (паровозик в одном направлении).
                traffic_sum += tc.read(pos, dir);
            }
            prev_node = path[d];
        }
        dist += static_cast<int64_t>(traffic_lambda * traffic_sum);
    }

    // Traffic-Flow alignment bonus: считаем число F-шагов op, совпадающих
    // с paths_[r] от текущей клетки. Через op_poses (per-step cells), а не
    // start/end — фиксит case `[R,R,F]` (rotate-then-forward оставляет
    // start_cell == end_cell у старого progress_bonus).
    //
    // Семантика: op[`F,F,F`] полностью вдоль path → score=3. Op[`R,R,F`] где F
    // вдоль path → score=1. Op[`F`] перпендикулярно path → 0. WAIT → 0.
    // dist −= λ × score → planner предпочитает op'ы продвигающие по TFLOW.
    const double tflow_lambda = cfg_epibt.tflow_lambda;
    const double tflow_off_path_lambda = cfg_epibt.tflow_off_path_lambda;
    if (tflow_lambda > 0.0 || tflow_off_path_lambda > 0.0) {
        const TrafficFlow &tflow = get_traffic_flow();
        if (tflow.is_ready()) {
            const uint32_t lookahead = cfg_epibt.tflow_prefix == 0u
                                               ? 50u
                                               : cfg_epibt.tflow_prefix;
            const uint32_t start_cell =
                    get_graph().get_pos(concept_node[r][step]).get_pos();

            if (tflow_lambda > 0.0) {
                const auto &poses_path = oneshot_poses_path(
                        concept_node[r][step], desired);
                const int32_t alignment = tflow.get_alignment_score(
                        r, start_cell, poses_path, lookahead);
                dist -= static_cast<int64_t>(tflow_lambda
                                              * static_cast<double>(alignment));
            }

            if (tflow_off_path_lambda > 0.0) {
                // End cell op'а — последняя клетка poses_path.
                const auto &poses_path2 = oneshot_poses_path(
                        concept_node[r][step], desired);
                const uint32_t end_cell = poses_path2.empty()
                                                  ? start_cell
                                                  : poses_path2.back();
                const uint32_t penalty = tflow.get_off_path_penalty(
                        r, end_cell, lookahead, cfg_epibt.tflow_off_path_cap);
                dist += static_cast<int64_t>(tflow_off_path_lambda
                                              * static_cast<double>(penalty));
            }
        }
    }

    dist = dist * static_cast<int64_t>(get_operations().size()) - desired;
    return dist;
}

bool MSEPIBTX::is_task_finished_at_step(uint32_t r, uint32_t step) const {
    ASSERT(r < robots.size(), 446, "invalid r");
    ASSERT(step < min_plan_steps, 447, "invalid step");
    const auto &targets_seq = robots[r].targets;
    if (targets_seq.empty()) {
        return false;
    }
    return concept_target_idx[r][step] >= targets_seq.size();
}

int64_t MSEPIBTX::get_smart_dist(uint32_t r, uint32_t desired) const {
    return smart_dist_dp[r][desired];
}

void MSEPIBTX::update_score(uint32_t r, uint32_t desired, int sign) {
    const int64_t diff = get_smart_dist(r, 0) - get_smart_dist(r, desired);
    cur_score += sign * diff * robot_power[r];
}

void MSEPIBTX::add_path(uint32_t r, uint32_t step) {
    ASSERT(r < robots.size(), 413, "invalid r");
    ASSERT(desired_op[r][step] < get_operations().size(), 414, "invalid desired");
    ASSERT(step < min_plan_steps, 415, "invalid step");

    const uint32_t desired = desired_op[r][step];
    const uint32_t start_node = concept_node[r][step];
    const auto &op = get_operations()[desired];
    const auto &nodes_path = oneshot_nodes_path(start_node, desired);
    const auto &poses_path = oneshot_poses_path(start_node, desired);

    const uint32_t op_len = get_config().planner.epibt.depth;
    const uint32_t reservation_horizon = static_cast<uint32_t>(used_pos[0].size());

    uint32_t prev_node = start_node;

    for (uint32_t depth = 0; depth < op_len; depth++) {
        const uint32_t plan_step = step + depth;
        if (plan_step >= reservation_horizon) {
            break;
        }
        const uint32_t to_pos = poses_path[depth];
        const uint32_t to_node = nodes_path[depth];

        if (to_pos != 0) {
            ASSERT(to_pos < used_pos.size(), 416, "invalid to_pos");
            // Force-or-skip вместо ASSERT 417. На CURRENT-роботах (DEFAULT/SYNC/
            // TICK) конфликтов нет → слот всегда свободен → резервируем как
            // прежде (byte-identical). На PREDICTED STEP-снапшоте два агента
            // могут быть форснуты в одну клетку (физически невозможно) — раньше
            // ASSERT abort'ил async-воркер (MSEPIBTX·STEP segfault). Резервируем
            // только свободное; конфликт разрулит PIBT-фаза build_impl (SKIP/
            // PUSH), остаток — ActionModel (downgrade в W). remove_path снимает
            // симметрично только своё (==r) — транзакции build_impl консистентны.
            if (used_pos[to_pos][plan_step] == static_cast<uint32_t>(-1)) {
                used_pos[to_pos][plan_step] = r;
            }
        }

        if (op[depth] == ActionType::FORWARD && to_pos != 0) {
            const std::array<uint32_t, 6> &dir_edges = get_graph().get_forward_edges(prev_node);
            for (const uint32_t edge_id: dir_edges) {
                if (edge_id == 0) {
                    continue;
                }
                ASSERT(edge_id < used_edge.size(), 418, "invalid directed edge id");
                if (used_edge[edge_id][plan_step] == static_cast<uint32_t>(-1)) {
                    used_edge[edge_id][plan_step] = r;
                }
            }
        }

        // Если poses_path[depth] == 0, путь op обрывается off-graph/в стену
        // на этом depth: оставляем agent_horizon = WAIT, чтобы executor
        // не получил F-в-стену (приводит к out-of-bounds в predicted_states).
        if (to_pos != 0) {
            agent_horizon[r][plan_step] = op[depth];
        } else {
            agent_horizon[r][plan_step] = ActionType::WAIT;
        }

        prev_node = to_node;
    }

    update_score(r, desired, +1);

    // agent_active_step отражает текущее окно агента и используется
    // MSEPIBTX_LNS2 для idempotent destroy. После любого add_path окно
    // у r существует (фактически = [step, step+op_len)), поэтому
    // обновляем безусловно.
    agent_active_step[r] = static_cast<int64_t>(step);
}

void MSEPIBTX::remove_path(uint32_t r, uint32_t step) {
    ASSERT(r < robots.size(), 420, "invalid r");
    ASSERT(desired_op[r][step] < get_operations().size(), 421, "invalid desired");
    ASSERT(step < min_plan_steps, 422, "invalid step");

    const uint32_t desired = desired_op[r][step];
    const uint32_t start_node = concept_node[r][step];
    const auto &op = get_operations()[desired];
    const auto &nodes_path = oneshot_nodes_path(start_node, desired);
    const auto &poses_path = oneshot_poses_path(start_node, desired);

    const uint32_t op_len = get_config().planner.epibt.depth;

    uint32_t prev_node = start_node;

    for (uint32_t depth = 0; depth < op_len; depth++) {
        const uint32_t to_pos = poses_path[depth];
        const uint32_t to_node = nodes_path[depth];
        const uint32_t plan_step = step + depth;

        if (plan_step >= used_pos[0].size()) {
            break;
        }

        if (to_pos != 0) {
            ASSERT(to_pos < used_pos.size(), 423, "invalid to_pos");
            // Симметрично add_path force-or-skip: снимаем только если слот наш
            // (==r). На CURRENT-роботах всегда наш → byte-identical; на STEP
            // конфликтный слот может принадлежать другому агенту (мы его не
            // зарезервировали) → не трогаем (раньше ASSERT 424 abort).
            if (used_pos[to_pos][plan_step] == r) {
                used_pos[to_pos][plan_step] = static_cast<uint32_t>(-1);
            }
        }

        if (op[depth] == ActionType::FORWARD && to_pos != 0) {
            const std::array<uint32_t, 6> &dir_edges = get_graph().get_forward_edges(prev_node);
            for (const uint32_t edge_id: dir_edges) {
                if (edge_id == 0) {
                    continue;
                }
                ASSERT(edge_id < used_edge.size(), 425, "invalid directed edge id");
                if (used_edge[edge_id][plan_step] == r) {
                    used_edge[edge_id][plan_step] = static_cast<uint32_t>(-1);
                }
            }
        }

        agent_horizon[r][plan_step] = ActionType::WAIT;

        prev_node = to_node;
    }

    update_score(r, desired, -1);

    // После remove_path у r нет активного окна.
    agent_active_step[r] = -1;
}

MSEPIBTX::RetType MSEPIBTX::build_impl(uint32_t r, uint32_t step) {
    if (recursion_counter % 4 == 0 && planner_deadline_reached(end_time)) {
        return RetType::REJECTED;
    }

    if (visited[r] != visited_counter) {
        visited_num[r] = 0;
    }
    visited_num[r]++;
    visited[r] = visited_counter;
    curr_visited[r] = visited_counter;

    const uint32_t old_desired = desired_op[r][step];
    for (const uint32_t desired: robot_desires[r]) {
        op_considered_run_++;
        desired_op[r][step] = desired;
        const uint32_t to_r = get_used(r, step);
        if (to_r == static_cast<uint32_t>(-1)) {
            op_accepted_run_++;
            add_path(r, step);
            return RetType::ACCEPTED;
        } else if (to_r == static_cast<uint32_t>(-2)) {
            op_multi_conflict_skip_run_++;
        } else {
            ASSERT(to_r < robots.size(), 430, "invalid to_r: " + std::to_string(to_r));

            if (curr_visited[to_r] == visited_counter ||
                (visited[to_r] == visited_counter && visited_num[to_r] >= get_config().planner.epibt.revisit) ||
                robots[to_r].priority <= inheritance_priority) {
                continue;
            }

            // FIX-1 связанное: inheritance корректно только если у to_r
            // окно ВЛАДЕЕТ именно step-индексом step. В base solve это
            // всегда true (все агенты sync через tail-phase). В
            // MSEPIBTX_LNS2::repair_agent (post-solve) на step==last_step
            // off-graph агенты могут иметь agent_active_step != last_step —
            // skip такого to_r чтобы remove_path не упал в ASSERT 424.
            if (agent_active_step[to_r] != static_cast<int64_t>(step)) {
                continue;
            }

            // EPIBTX-style inheritance: snimaem to_r's path в его текущем
            // окне [step, step+L-1], ставим наш путь, рекурсивно вызываем
            // build_impl(to_r, step) чтобы to_r нашёл альтернативу. Это
            // работает на любом step, потому что окно у to_r всегда занимает
            // ровно L клеток в [step, step+L-1] (через remove+add+shift loop
            // в solve()).
            remove_path(to_r, step);
            add_path(r, step);

            recursion_counter++;
            const RetType res = build_impl(to_r, step);
            if (res == RetType::ACCEPTED) {
                return res;
            } else if (res == RetType::REJECTED) {
                remove_path(r, step);
                add_path(to_r, step);
                desired_op[r][step] = old_desired;
                return res;
            }

            remove_path(r, step);
            add_path(to_r, step);
        }
    }

    desired_op[r][step] = old_desired;
    curr_visited[r] = 0;
    return RetType::FAILED;
}

void MSEPIBTX::build(uint32_t r, uint32_t step) {
    recursion_counter = 0;
    inheritance_priority = robots[r].priority;
    if (step < plan_stats_.build_attempted.size()) {
        plan_stats_.build_attempted[step]++;
    }
    remove_path(r, step);
    const RetType res = build_impl(r, step);
    if (res != RetType::ACCEPTED) {
        add_path(r, step);
        if (step < plan_stats_.build_failed.size()) {
            plan_stats_.build_failed[step]++;
        }
    } else {
        if (step < plan_stats_.build_accepted.size()) {
            plan_stats_.build_accepted[step]++;
        }
        if (r < per_agent_accepts_.size()) {
            per_agent_accepts_[r]++;
        }
    }
}

void MSEPIBTX::on_step_after_build(uint32_t /*step*/) {
}

void MSEPIBTX::init_used_pos_edge_and_order() {
    {
        order.resize(robots.size());
        std::iota(order.begin(), order.end(), 0);
        std::stable_sort(order.begin(), order.end(), [&](uint32_t lhs, uint32_t rhs) {
            return robots[lhs].priority < robots[rhs].priority;
        });

        std::vector<int32_t> weight(robots.size());

        for (uint32_t i = 0; i < robots.size(); i++) {
            weight[order[i]] = i;
        }
        const int32_t max_weight = robots.size() + 1;

        robot_power.resize(robots.size());
        for (uint32_t r = 0; r < robots.size(); r++) {
            double power = (max_weight - weight[r]) * 1.0 / max_weight;
            if (robots[r].is_disable()) {
                power = 0;
            }
            power = power * power;
            robot_power[r] = power;
        }

        std::stable_sort(order.begin(), order.end(), [&](uint32_t lhs, uint32_t rhs) {
            return std::tie(robot_power[lhs], lhs) > std::tie(robot_power[rhs], rhs);
        });
    }

    {
        const uint32_t op_len = get_config().planner.epibt.depth;
        const uint32_t reservation_horizon = min_plan_steps + op_len;
        const std::vector<uint32_t> value(reservation_horizon, static_cast<uint32_t>(-1));
        used_pos.assign(get_map().get_size(), value);
        used_edge.assign(get_graph().get_directed_edges_size(), value);

        agent_horizon.assign(robots.size(), std::vector<ActionType>(reservation_horizon, ActionType::WAIT));
    }
    agent_active_step.assign(robots.size(), -1);

    concept_node.assign(robots.size(), std::vector<uint32_t>(min_plan_steps, 0));
    for (uint32_t r = 0; r < robots.size(); r++) {
        concept_node[r][0] = robots[r].node;
    }

    concept_target.assign(robots.size(), std::vector<uint32_t>(min_plan_steps, 0));
    concept_target_idx.assign(robots.size(), std::vector<uint32_t>(min_plan_steps, 0));
    for (uint32_t r = 0; r < robots.size(); r++) {
        concept_target_idx[r][0] = 0;
        if (!robots[r].targets.empty()) {
            concept_target[r][0] = robots[r].targets[0];
        } else {
            concept_target[r][0] = robots[r].target;
        }
    }
}

void MSEPIBTX::init_seed_desires() {
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (!primitive_lock_allows(robots[r], desired_op[r][0])) {
            // Seed-операция (operations[r]) нарушает primitive-lock — берём первый
            // валидный кандидат из robot_desires (он уже отфильтрован
            // primitive_lock'ом при построении, см. ctor:763). Если кандидатов нет
            // вообще — у mid-primitive робота нет валидной continuation на
            // PREDICTED STEP-состоянии. Раньше тут падал ASSERT 433/434 →
            // FAILED_ASSERT abort прямо в async worker_loop → MSEPIBTX·STEP
            // segfault на multi-agent картах. Зеркалим EPIBTX::skipped_init_
            // (epibtx.cpp:2679): помечаем агента skipped, не резервируем, build/
            // tail его пропускают, agent_horizon остаётся WAIT — Simulator всё
            // равно форсит примитив.
            if (robot_desires[r].empty()) {
                skipped_init_[r] = true;
                continue;
            }
            desired_op[r][0] = robot_desires[r][0];
        }

        add_path(r, 0);
    }
}

MSEPIBTX::MSEPIBTX(World &new_robots, TimePoint end_time_arg, const std::vector<uint32_t> &operations,
                   uint32_t min_plan_steps_arg, no_seed_init_t)
    : robots(new_robots), end_time(end_time_arg), min_plan_steps(min_plan_steps_arg),
      visited(robots.size()), visited_num(robots.size()), curr_visited(robots.size()) {

    ASSERT(min_plan_steps >= 1, 435, "MSEPIBTX: min_plan_steps must be >= 1");
    ASSERT(operations.size() == robots.size(), 443,
           "MSEPIBTX: operations.size() must equal robots.size()");

    desired_op.assign(robots.size(), std::vector<uint32_t>(min_plan_steps, 0));
    for (uint32_t r = 0; r < robots.size(); r++) {
        desired_op[r][0] = operations[r];
    }

    {
        bool has_F = false, has_R = false, has_C = false, has_W = false;
        const auto &ops = get_operations();
        for (uint32_t i = 0; i < ops.size(); i++) {
            if (ops[i].empty()) {
                continue;
            }
            switch (ops[i][0]) {
                case ActionType::FORWARD:
                    has_F = true;
                    break;
                case ActionType::ROTATE:
                    has_R = true;
                    break;
                case ActionType::COUNTER_ROTATE:
                    has_C = true;
                    break;
                case ActionType::WAIT:
                    has_W = true;
                    break;
            }
        }
        ASSERT(has_F && has_R && has_C && has_W, 436,
               "MSEPIBTX: operations pool must contain at least one operation per starting action");
    }

    init_used_pos_edge_and_order();

    plan_stats_.init(plan_stats_planner_name_, static_cast<uint32_t>(robots.size()),
                     min_plan_steps, get_config().planner.epibt.depth, 1);
    per_agent_accepts_.assign(robots.size(), 0);
    skipped_init_.assign(robots.size(), false);
    initial_agent_nodes_.resize(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        initial_agent_nodes_[r] = robots[r].node;
    }

    {
        smart_dist_dp.resize(robots.size(), std::vector<int64_t>(get_operations().size()));

        for (uint32_t r = 0; r < robots.size(); r++) {
            for (uint32_t desired = 0; desired < get_operations().size(); desired++) {
                if (!validate_path(r, desired, 0)) {
                    smart_dist_dp[r][desired] = static_cast<int64_t>(get_operations().size());
                    continue;
                }
                smart_dist_dp[r][desired] = get_smart_dist_IMPL(r, desired, 0);
            }
        }
    }

    {
        robot_desires.resize(robots.size());

        for (uint32_t r = 0; r < robots.size(); r++) {
            std::vector<std::pair<int64_t, uint32_t>> steps;
            for (uint32_t desired = 1; desired < get_operations().size(); desired++) {
                if (!validate_path(r, desired, 0)) {
                    continue;
                }
                if (!primitive_lock_allows(robots[r], desired)) {
                    continue;
                }
                const int64_t priority = get_smart_dist(r, desired);
                steps.emplace_back(priority, desired);
            }
            std::reverse(steps.begin(), steps.end());
            std::stable_sort(steps.begin(), steps.end());
            for (auto [priority, desired]: steps) {
                robot_desires[r].push_back(desired);
            }
        }
    }
}

MSEPIBTX::MSEPIBTX(World &new_robots, TimePoint end_time_arg, const std::vector<uint32_t> &operations,
                   uint32_t min_plan_steps_arg)
    : MSEPIBTX(new_robots, end_time_arg, operations, min_plan_steps_arg, no_seed_init) {
    init_seed_desires();
}

void MSEPIBTX::reset_run_stats() {
    op_considered_run_ = 0;
    op_accepted_run_ = 0;
    op_multi_conflict_skip_run_ = 0;
}

void MSEPIBTX::prepare_step(uint32_t step) {
    if (step > 0) {
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (is_task_finished_at_step(r, step)) {
                continue;
            }
            for (uint32_t op_id = 0; op_id < get_operations().size(); op_id++) {
                if (!validate_path(r, op_id, step)) {
                    smart_dist_dp[r][op_id] =
                            static_cast<int64_t>(get_operations().size());
                    continue;
                }
                smart_dist_dp[r][op_id] = get_smart_dist_IMPL(r, op_id, step);
            }

            std::vector<std::pair<int64_t, uint32_t>> sorted_desires;
            sorted_desires.reserve(get_operations().size());
            for (uint32_t op_id = 1; op_id < get_operations().size(); op_id++) {
                if (!validate_path(r, op_id, step)) {
                    continue;
                }
                sorted_desires.emplace_back(get_smart_dist(r, op_id), op_id);
            }
            std::reverse(sorted_desires.begin(), sorted_desires.end());
            std::stable_sort(sorted_desires.begin(), sorted_desires.end());
            robot_desires[r].clear();
            for (const auto &item: sorted_desires) {
                robot_desires[r].push_back(item.second);
            }
        }
    }

    visited_counter++;
    for (uint32_t r = 0; r < robots.size(); r++) {
        visited[r] = 0;
        curr_visited[r] = 0;
    }
}

bool MSEPIBTX::run_build_phase(uint32_t step) {
    bool time_out = false;
    for (const uint32_t r: order) {
        if (planner_deadline_reached(end_time)) {
            time_out = true;
            break;
        }
        if (skipped_init_[r]) {
            continue;
        }
        if (visited[r] != visited_counter) {
            if (is_task_finished_at_step(r, step)) {
                visited[r] = visited_counter;
                if (step < plan_stats_.build_finished_skip.size()) {
                    plan_stats_.build_finished_skip[step]++;
                }
                continue;
            }
            build(r, step);
        }
    }
    return !time_out;
}

void MSEPIBTX::run_tail_phase(uint32_t step) {
    const uint32_t op_len = get_config().planner.epibt.depth;
    const uint32_t reservation_horizon = static_cast<uint32_t>(used_pos[0].size());
    const uint32_t tail_step = step + op_len;

    for (uint32_t r = 0; r < robots.size(); r++) {
            // skipped_init_ агент не был зарезервирован на seed-шаге и не строится
            // в build — у него нет активного окна для сдвига. agent_horizon
            // остаётся WAIT (Simulator форсит примитив). Пропускаем целиком.
            if (skipped_init_[r]) {
                continue;
            }
            // Если агент уже завершил задачу к началу этого шага — он "выключен"
            // и не имеет активного окна. Просто протаскиваем done-состояние
            // в step+1, без сдвига desired/concept.
            if (is_task_finished_at_step(r, step)) {
                concept_node[r][step + 1] = concept_node[r][step];
                concept_target_idx[r][step + 1] = concept_target_idx[r][step];
                concept_target[r][step + 1] = concept_target[r][step];
                if (step < plan_stats_.tail_task_done.size()) {
                    plan_stats_.tail_task_done[step]++;
                }
                continue;
            }

            const uint32_t op_used = desired_op[r][step];
            const auto &old_op_actions = get_operations()[op_used];
            const auto &old_nodes_path = oneshot_nodes_path(concept_node[r][step], op_used);
            const auto &old_poses_path = oneshot_poses_path(concept_node[r][step], op_used);

            const uint32_t new_concept = old_nodes_path[0];
            if (new_concept == 0) {
                // off-graph (path обрывается). Не двигаем окно r вправо;
                // concept_node[r][step+1] и desired_op[r][step+1]
                // остаются нулевыми (init defaults). На step+1 build phase
                // получит валидные no-op behavior (validate_path = false
                // для всех op, FAILED → add_path с node=0 → no-op по
                // таблицам, agent_active_step переустановится в step+1).
                // Окно r фактически зависает — это известное ограничение
                // базы, MSEPIBTX_LNS2 не пытается его исправить.
                concept_target_idx[r][step + 1] = concept_target_idx[r][step];
                concept_target[r][step + 1] = concept_target[r][step];
                if (step < plan_stats_.tail_off_graph.size()) {
                    plan_stats_.tail_off_graph[step]++;
                }
                continue;
            }

            // Продвижение цели: если new_concept приходится на текущий
            // waypoint, переключаемся на следующий.
            uint32_t new_target_idx = concept_target_idx[r][step];
            const auto &targets_seq = robots[r].targets;
            if (!targets_seq.empty() && new_target_idx < targets_seq.size()) {
                const uint32_t cur_pos = get_graph().get_pos(new_concept).get_pos();
                if (cur_pos == concept_target[r][step]) {
                    new_target_idx++;
                }
            }
            const bool task_done_at_next =
                    !targets_seq.empty() && new_target_idx >= targets_seq.size();

            concept_target_idx[r][step + 1] = new_target_idx;
            if (!targets_seq.empty()) {
                if (task_done_at_next) {
                    concept_target[r][step + 1] = 0;
                } else {
                    concept_target[r][step + 1] = targets_seq[new_target_idx];
                }
            } else {
                concept_target[r][step + 1] = concept_target[r][step];
            }

            // Снимаем "head"-бронь у текущего шага.
            const uint32_t pos_at_step = old_poses_path[0];
            if (pos_at_step != 0) {
                // Force-or-skip remove (как add_path): снимаем только своё. На
                // STEP-конфликте слот мог принадлежать другому агенту (мы его не
                // зарезервировали из-за force-or-skip) → не трогаем (раньше
                // ASSERT 444/445 abort'ил async-воркер).
                if (used_pos[pos_at_step][step] == r) {
                    used_pos[pos_at_step][step] = static_cast<uint32_t>(-1);
                }

                if (old_op_actions[0] == ActionType::FORWARD) {
                    const std::array<uint32_t, 6> &dir_edges =
                            get_graph().get_forward_edges(concept_node[r][step]);
                    for (const uint32_t edge_id: dir_edges) {
                        if (edge_id == 0) {
                            continue;
                        }
                        if (used_edge[edge_id][step] == r) {
                            used_edge[edge_id][step] = static_cast<uint32_t>(-1);
                        }
                    }
                }
            }

            concept_node[r][step + 1] = new_concept;

            if (task_done_at_next) {
                if (step < plan_stats_.tail_task_done.size()) {
                    plan_stats_.tail_task_done[step]++;
                }
                // Агент завершил задачу на step+1: убираем остаточные брони
                // [step+1..step+op_len-1] от add_path шага step и НЕ добавляем
                // tail-shelf. agent_horizon[r][step] (= op_used[0], действие,
                // которое привело на цель) уже зафиксирован в step через
                // add_path этого шага и не сбрасывается. Оставшиеся шаги
                // окна — WAIT по умолчанию.
                uint32_t prev_node = new_concept;
                for (uint32_t depth = 1; depth < op_len; depth++) {
                    const uint32_t plan_step = step + depth;
                    if (plan_step >= reservation_horizon) {
                        break;
                    }
                    const uint32_t to_pos = old_poses_path[depth];
                    const uint32_t to_node = old_nodes_path[depth];
                    if (to_pos != 0 && used_pos[to_pos][plan_step] == r) {
                        used_pos[to_pos][plan_step] = static_cast<uint32_t>(-1);
                    }
                    if (old_op_actions[depth] == ActionType::FORWARD && to_pos != 0) {
                        const std::array<uint32_t, 6> &dir_edges =
                                get_graph().get_forward_edges(prev_node);
                        for (const uint32_t edge_id: dir_edges) {
                            if (edge_id == 0) {
                                continue;
                            }
                            if (used_edge[edge_id][plan_step] == r) {
                                used_edge[edge_id][plan_step] =
                                        static_cast<uint32_t>(-1);
                            }
                        }
                    }
                    agent_horizon[r][plan_step] = ActionType::WAIT;
                    prev_node = to_node;
                }
                desired_op[r][step + 1] = 0;
                agent_active_step[r] = -1;
                continue;
            }

            const uint32_t shifted_op = get_operation_next(op_used);
            const auto &shifted_op_actions = get_operations()[shifted_op];
            desired_op[r][step + 1] = shifted_op;

            if (tail_step >= reservation_horizon) {
                agent_active_step[r] = static_cast<int64_t>(step + 1);
                continue;
            }

            const auto &new_poses_path =
                    oneshot_poses_path(new_concept, shifted_op);

            const uint32_t tail_depth = op_len - 1;
            const uint32_t tail_pos = new_poses_path[tail_depth];

            if (tail_pos != 0) {
                ASSERT(tail_pos < used_pos.size(), 440, "invalid tail_pos");
                // Force-or-skip reserve (как add_path): резервируем только
                // свободное, раньше ASSERT 441 abort'ил async-воркер на STEP.
                if (used_pos[tail_pos][tail_step] == static_cast<uint32_t>(-1)) {
                    used_pos[tail_pos][tail_step] = r;
                }
                agent_horizon[r][tail_step] = shifted_op_actions[tail_depth];
            } else {
                agent_horizon[r][tail_step] = ActionType::WAIT;
            }
            if (step < plan_stats_.tail_normal.size()) {
                plan_stats_.tail_normal[step]++;
            }

            // Tail-phase сдвинул окно r на 1 шаг вправо: шапка step снята,
            // tail_step добавлен. Обновляем active_step синхронно (без
            // assert: edge case с tail_pos==0 отлично работает в семантике
            // base, но в active-step учёте даёт расхождение — это не наш
            // фикс и решается через инвариант "active_step = текущий step
            // окна агента", обновляется здесь).
            agent_active_step[r] = static_cast<int64_t>(step + 1);
    }
}

void MSEPIBTX::finalize_run_stats() const {
    log_opsel_stats_if_enabled(op_considered_run_, op_accepted_run_, op_multi_conflict_skip_run_);
}

namespace {
// thread_local: WAIT-стрики должны копиться МЕЖДУ plan-call'ами (солвер свежий
// каждый вызов), но solve() из одного потока-владельца — глобальный static здесь
// давал data race при N потоках PMSEPIBTX-портфеля (конкурентный vector::assign).
// В STEP/DEFAULT/SYNC поток-владелец один и тот же между вызовами → семантика
// стриков сохранена; в короткоживущих портфельных потоках детектор инертен.
DeadlockForceState &msepibtx_deadlock_state() {
    static thread_local DeadlockForceState inst;
    return inst;
}
} // namespace

void MSEPIBTX::solve() {
    reset_run_stats();
    uint32_t completed = 0;
    bool timed_out = false;
    for (uint32_t step = 0; step < min_plan_steps; step++) {
        prepare_step(step);
        if (!run_build_phase(step)) {
            timed_out = true;
            break;// time-out
        }
        on_step_after_build(step);
        completed = step + 1;
        if (planner_deadline_reached(end_time)) {
            timed_out = true;
            break;
        }
        if (step + 1 >= min_plan_steps) {
            break;
        }
        run_tail_phase(step);
    }

    if (plan_stats_enabled()) {
        plan_stats_.solve_steps_completed = completed;
        plan_stats_.solve_timed_out = timed_out;
        plan_stats_.tally_action_distribution(agent_horizon, initial_agent_nodes_);
        plan_stats_.tally_stuck_agents(per_agent_accepts_);
        plan_stats_.log_if_enabled();
    }
    finalize_run_stats();

    // Idea 8 (TD): deadlock detection + force-rotate.
    {
        std::vector<ActionType> first_actions(robots.size(), ActionType::WAIT);
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (!agent_horizon[r].empty()) {
                first_actions[r] = agent_horizon[r][0];
            }
        }
        const auto decision = compute_deadlock_force_rotate(
                robots, first_actions, msepibtx_deadlock_state());
        if (decision.forced_agent != static_cast<uint32_t>(-1)) {
            const uint32_t r = decision.forced_agent;
            if (r < agent_horizon.size() && !agent_horizon[r].empty()) {
                agent_horizon[r][0] = decision.chosen_action;
            }
        }
    }
}

double MSEPIBTX::get_score() const {
    return cur_score;
}

std::vector<uint32_t> MSEPIBTX::get_desires() const {
    std::vector<uint32_t> result(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        result[r] = desired_op[r][0];
    }
    return result;
}

std::vector<std::vector<ActionType>> MSEPIBTX::get_action_horizon() const {
    return agent_horizon;
}

uint32_t MSEPIBTX::get_min_plan_steps() const {
    return min_plan_steps;
}

} // namespace straple
