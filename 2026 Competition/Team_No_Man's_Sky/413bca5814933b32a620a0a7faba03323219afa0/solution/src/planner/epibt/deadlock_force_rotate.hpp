#pragma once

// Idea 8 (портирована из TICK_DIJKSTRA): deadlock detection + force-rotate.
//
// Используется MSEPIBTX-линейкой. Планер держит thread_local
// DeadlockForceState (persistent между solve() вызовами потока-владельца
// в одном процессе/scenario).
//
// Два режима:
//   (a) Global all-wait: все non-disabled agents выбрали WAIT N тиков подряд
//       → симметричный deadlock. Pick один agent, force ROTATE/COUNTER_ROTATE.
//   (b) Per-agent stuck: один agent застрял в WAIT M тиков подряд → partial
//       stall. Force-rotate этот agent.
//
// На simple-7/-8 (densely packed: 8 agents на 9 клетках) это разница между
// 50 tasks (с idea 8) и 1 task (без), как показано в бенче TD vs MSEPIBTX.

#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/robot.hpp>
#include <planner/epibt/operations.hpp>

#include <cstdint>
#include <limits>
#include <vector>

namespace straple {

struct DeadlockForceState {
    int64_t consec_all_wait = 0;
    std::vector<int64_t> consec_wait_per_agent;
    // «Пчёлы»: подряд раундов, где агент ДВИГАЛСЯ (planned op != WAIT), но HM до цели
    // не снизилась. consec_wait у таких = 0 → нужен отдельный счётчик. Обновляется в
    // EPIBTX::solve() (osc_boost_thr>0), читается в recompute_order_and_power (OSC_BOOST).
    std::vector<int64_t> consec_noprogress_per_agent;
    int64_t last_forced_agent = -1;
};

// Result структура: forced=-1 если deadlock не обнаружен.
struct DeadlockForceDecision {
    uint32_t forced_agent = static_cast<uint32_t>(-1);
    ActionType chosen_action = ActionType::WAIT;
};

// first_actions: первое действие каждого агента из плана (что executor
// выполнит на следующем тике). N agents.
inline DeadlockForceDecision compute_deadlock_force_rotate(
        const Robots &robots,
        const std::vector<ActionType> &first_actions,
        DeadlockForceState &state,
        int64_t all_wait_threshold = 5,
        int64_t per_agent_threshold = 100) {
    DeadlockForceDecision out;
    const uint32_t n = static_cast<uint32_t>(robots.size());
    if (n == 0 || first_actions.size() < n) {
        return out;
    }

    // (a) Global all-wait detection.
    bool all_wait = true;
    for (uint32_t r = 0; r < n; r++) {
        if (robots[r].is_disable()) continue;
        if (first_actions[r] != ActionType::WAIT) {
            all_wait = false;
            break;
        }
    }
    if (all_wait) {
        state.consec_all_wait++;
    } else {
        state.consec_all_wait = 0;
    }

    // (b) Per-agent counter update.
    if (state.consec_wait_per_agent.size() != n) {
        state.consec_wait_per_agent.assign(n, 0);
    }
    for (uint32_t r = 0; r < n; r++) {
        if (first_actions[r] == ActionType::WAIT) {
            state.consec_wait_per_agent[r]++;
        } else {
            state.consec_wait_per_agent[r] = 0;
        }
    }

    auto agent_forceable = [&](uint32_t r) -> bool {
        if (robots[r].is_disable()) return false;
        if (robots[r].in_forward_primitive() ||
                robots[r].in_clockwise_rotation_primitive() ||
                robots[r].in_counter_rotation_primitive()) return false;
        if (robots[r].in_delay) return false;
        const uint32_t tgt = robots[r].target;
        if (tgt == 0) return false;
        if (get_hm().get(robots[r].node, tgt) == 0) return false;
        return true;
    };

    // Priority: per-agent stuck > global all-wait.
    uint32_t forced = static_cast<uint32_t>(-1);
    int64_t max_stuck = per_agent_threshold;
    for (uint32_t r = 0; r < n; r++) {
        if (!agent_forceable(r)) continue;
        if (state.consec_wait_per_agent[r] > max_stuck) {
            max_stuck = state.consec_wait_per_agent[r];
            forced = r;
        }
    }

    if (forced == static_cast<uint32_t>(-1) && state.consec_all_wait > all_wait_threshold) {
        const uint32_t start = static_cast<uint32_t>(
                (state.last_forced_agent + 1) % static_cast<int64_t>(n));
        for (uint32_t step = 0; step < n; step++) {
            const uint32_t r = (start + step) % n;
            if (!agent_forceable(r)) continue;
            forced = r;
            break;
        }
    }

    if (forced == static_cast<uint32_t>(-1)) {
        return out;
    }

    // Smart direction: pick CW vs CCW by HM after rotation.
    // Дополнительно требуем чтобы post-rotation node имел valid F neighbor —
    // EPIBTX-family operations все содержат F где-то (`verify_operation` режет
    // ops без F), и если после rotation F off-graph, get_paths returns all
    // zeros → validate_path=false → robot_desires.empty() → ASSERT в
    // ctor солвера на next tick.
    const uint32_t cw_node = get_graph().get_to_node(
            robots[forced].node, static_cast<uint32_t>(ActionType::ROTATE));
    const uint32_t ccr_node = get_graph().get_to_node(
            robots[forced].node, static_cast<uint32_t>(ActionType::COUNTER_ROTATE));
    const uint32_t cw_F = (cw_node != 0)
            ? get_graph().get_to_node(cw_node, static_cast<uint32_t>(ActionType::FORWARD))
            : 0;
    const uint32_t ccr_F = (ccr_node != 0)
            ? get_graph().get_to_node(ccr_node, static_cast<uint32_t>(ActionType::FORWARD))
            : 0;
    const bool cw_ok = cw_node != 0 && cw_F != 0;
    const bool ccr_ok = ccr_node != 0 && ccr_F != 0;
    if (!cw_ok && !ccr_ok) {
        // Ни одна rotation не даёт ориентацию с valid F.
        // Force-rotate туда заведёт agent в primitive без valid continuation op.
        state.consec_all_wait = 0;
        return out;
    }
    const uint32_t tgt = robots[forced].target;
    const uint64_t cw_hm = cw_ok
            ? static_cast<uint64_t>(get_hm().get(cw_node, tgt))
            : std::numeric_limits<uint64_t>::max();
    const uint64_t ccr_hm = ccr_ok
            ? static_cast<uint64_t>(get_hm().get(ccr_node, tgt))
            : std::numeric_limits<uint64_t>::max();
    out.forced_agent = forced;
    if (cw_ok && (!ccr_ok || cw_hm <= ccr_hm)) {
        out.chosen_action = ActionType::ROTATE;
    } else {
        out.chosen_action = ActionType::COUNTER_ROTATE;
    }
    state.last_forced_agent = static_cast<int64_t>(forced);
    state.consec_all_wait = 0;
    state.consec_wait_per_agent[forced] = 0;
    return out;
}

// Утилита для planner'ов которые хранят desires[r] = operation index.
// Возвращает первый valid operation index у которого op[0] == target_action.
// 0 = WAIT op fallback.
inline uint32_t find_op_starting_with(
        uint32_t r,
        ActionType target_action,
        const std::vector<std::vector<uint32_t>> &robot_desires) {
    if (r < robot_desires.size()) {
        for (uint32_t op_idx : robot_desires[r]) {
            const auto &op = get_operations()[op_idx];
            if (!op.empty() && op[0] == target_action) {
                return op_idx;
            }
        }
    }
    // Fallback: scan all ops.
    const auto &ops = get_operations();
    for (uint32_t i = 0; i < ops.size(); i++) {
        if (!ops[i].empty() && ops[i][0] == target_action) {
            return i;
        }
    }
    return 0;
}

} // namespace straple
