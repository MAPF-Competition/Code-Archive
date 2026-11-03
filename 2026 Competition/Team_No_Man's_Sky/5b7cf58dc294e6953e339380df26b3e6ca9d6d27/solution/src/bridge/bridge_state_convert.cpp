#include <bridge/shared_env_bridge.hpp>
#include <bridge/shared_env_bridge_internal.hpp>

#include "ActionModel.h"
#include "const.h"
#include "Plan.h"
#include "SharedEnv.h"
#include "States.h"
#include "Tasks.h"
#include <environment/action_model.hpp>
#include <utils/config.hpp>
#include <utils/debug_log.hpp>


// LoRR 3.1.0+: State uses current_action instead of MoveType{Transition,Rotation,None}.
// Straple Robot::move_phase теперь хранит ActionType:
//   FORWARD          — forward-in-progress
//   ROTATE           — clockwise-rotation-in-progress (CR)
//   COUNTER_ROTATE   — counter-clockwise-rotation-in-progress (CCR)
//   WAIT             — idle/free
// EPIBTX требует разделения CR/CCR: primitive-lock допускает только op[0]
// в точности равное текущему действию.
[[nodiscard]] straple::ActionType lorr_state_to_move_phase(const ::State &st) {
    const int maxc = st.counter.maxCount;
    const int cnt = st.counter.count;
    if (maxc > 0 && cnt > 0 && cnt < maxc) {
        if (st.current_action == Action::FW) {
            return straple::ActionType::FORWARD;
        }
        if (st.current_action == Action::CR) {
            return straple::ActionType::ROTATE;
        }
        if (st.current_action == Action::CCR) {
            return straple::ActionType::COUNTER_ROTATE;
        }
    }
    return straple::ActionType::WAIT;
}

#include <environment/environment.hpp>
#include <environment/graph.hpp>
#include <environment/graph_guidance.hpp>
#include <environment/guidance_map.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/action_model.hpp>
#include <environment/position.hpp>
#include <environment/robot.hpp>
#include <environment/task.hpp>
#include <utils/assert.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

namespace straple::bridge::detail {

[[nodiscard]] int delay_prefix_ticks_from_state(const ::State &st) {
    if (!st.delay.inDelay) {
        return 0;
    }
    static bool inited = false;
    static int v = 1;
    if (!inited) {
        inited = true;
        if (const char *p = std::getenv("LORR_STRAPLE_DELAY_PREFIX_TICKS")) {
            char *endp = nullptr;
            const long x = std::strtol(p, &endp, 10);
            if (endp != p) {
                v = std::max(0, static_cast<int>(x));
            }
        }
    }
    return v;
}

[[nodiscard]] const ::State &planning_state(const SharedEnvironment *env, int agent) {
    static const ::State k_fallback{};
    if (env == nullptr || agent < 0) {
        return k_fallback;
    }
    const size_t i = static_cast<size_t>(agent);
    if (i < env->curr_states.size()) {
        return env->curr_states[i];
    }
    if (i < env->system_states.size()) {
        return env->system_states[i];
    }
    if (!env->curr_states.empty()) {
        return env->curr_states[0];
    }
    return k_fallback;
}

[[nodiscard]] int clamp_cell_index(const SharedEnvironment *env, int loc, const char *ctx, int agent_idx) {
    if (env == nullptr || env->rows <= 0 || env->cols <= 0) {
        return 0;
    }
    const int map_sz = static_cast<int>(env->map.size());
    const int cells = env->rows * env->cols;
    int cap = cells;
    if (map_sz > 0) {
        cap = std::min(cap, map_sz);
    }
    if (cap <= 0) {
        return 0;
    }
    if (loc < 0 || loc >= cap) {
        const int fixed = std::clamp(loc, 0, cap - 1);
        if (env_flag("LORR_STRAPLE_STATE_CLAMP_LOG")) {
            DEBUG_LOG("[straple_state_clamp] ", ctx, " agent=", agent_idx, " loc=", loc, " -> ", fixed,
                      " (cap=", cap, " rows*cols=", cells, " map.size=", map_sz, ")");
        }
        return fixed;
    }
    return loc;
}

void clamp_agent_on_grid(const SharedEnvironment *env, ::State &st, const char *ctx, int agent_idx) {
    st.location = clamp_cell_index(env, st.location, ctx, agent_idx);
    if (st.orientation < 0 || st.orientation >= 4) {
        st.orientation = 0;
    }
}

void copy_planning_snapshot(const SharedEnvironment *env, std::vector<::State> &out) {
    out.clear();
    if (env == nullptr || env->num_of_agents <= 0) {
        return;
    }
    out.resize(static_cast<size_t>(env->num_of_agents));
    for (int i = 0; i < env->num_of_agents; i++) {
        const size_t ui = static_cast<size_t>(i);
        if (ui < env->curr_states.size()) {
            out[ui] = env->curr_states[ui];
        } else if (ui < env->system_states.size()) {
            out[ui] = env->system_states[ui];
        } else {
            out[ui] = ::State{};
        }
        clamp_agent_on_grid(env, out[ui], "copy_planning_snapshot", i);
    }
}

void fill_robots_from_roll(SharedEnvironment *env, Robots &robots, const std::vector<::State> &roll) {
    ASSERT(static_cast<int>(roll.size()) == env->num_of_agents, 3, "fill_robots_from_roll: roll size mismatch");
    for (int i = 0; i < env->num_of_agents; i++) {
        Robot &robot = robots[static_cast<uint32_t>(i)];
        const ::State &st = roll[static_cast<size_t>(i)];
        const int cell = clamp_cell_index(env, st.location, "fill_robots_from_roll", i);
        ASSERT(static_cast<size_t>(cell) < env->map.size(), 4, "fill_robots_from_roll: cell out of map");
        ASSERT(env->map[static_cast<size_t>(cell)] == 0, 5, "fill_robots_from_roll: agent cell is obstacle");
        uint32_t ori = 0;
        if (st.orientation >= 0 && st.orientation < 4) {
            ori = static_cast<uint32_t>(st.orientation);
        }
        robot.pos = Position(static_cast<uint32_t>(cell + 1), ori);
        robot.node = get_graph().get_node(robot.pos);
        robot.move_phase = lorr_state_to_move_phase(st);
        robot.primitive_progress = static_cast<int16_t>(st.counter.count);
        robot.primitive_duration = static_cast<int16_t>(st.counter.maxCount);
        robot.in_delay = st.delay.inDelay;
        robot.delay_prefix_ticks = static_cast<int16_t>(delay_prefix_ticks_from_state(st));
        ASSERT(robot.node != 0, 6, "fill_robots_from_roll: graph node 0 for agent " + std::to_string(i));
        int tid = -1;
        if (static_cast<size_t>(i) < env->curr_task_schedule.size()) {
            tid = env->curr_task_schedule[static_cast<size_t>(i)];
        }
        if (tid < 0) {
            robot.task_id = static_cast<uint32_t>(-1);
            robot.priority = static_cast<uint32_t>(-1);
            robot.target = static_cast<uint32_t>(cell + 1);
            robot.targets.clear();
        } else {
            auto tp_it = env->task_pool.find(tid);
            ASSERT(tp_it != env->task_pool.end(), 7, "fill_robots_from_roll: curr_task_schedule references missing task_id " + std::to_string(tid));
            const ::Task &t = tp_it->second;
            if (t.locations.empty() || t.idx_next_loc < 0 ||
                static_cast<size_t>(t.idx_next_loc) >= t.locations.size()) {
                robot.task_id = static_cast<uint32_t>(-1);
                robot.priority = static_cast<uint32_t>(-1);
                robot.target = static_cast<uint32_t>(cell + 1);
                robot.targets.clear();
            } else {
                robot.task_id = static_cast<uint32_t>(tid);
                const int raw_next = t.locations[static_cast<size_t>(t.idx_next_loc)];
                const int next_cell = clamp_cell_index(env, raw_next, "fill_robots_task_next", i);
                ASSERT(static_cast<size_t>(next_cell) < env->map.size(), 8, "fill_robots_from_roll: task cell out of map");
                ASSERT(env->map[static_cast<size_t>(next_cell)] == 0, 9, "fill_robots_from_roll: task next cell is obstacle");
                robot.target = static_cast<uint32_t>(next_cell + 1);

                std::vector<uint32_t> &targets_seq = robot.targets;
                targets_seq.clear();
                targets_seq.reserve(t.locations.size() - static_cast<size_t>(t.idx_next_loc));
                // Первый waypoint совпадает с robots[i].target, чтобы concept_target[r][0]
                // строго равнялся robots[r].target (см. init_used_pos_edge_and_order).
                targets_seq.push_back(static_cast<uint32_t>(next_cell + 1));
                for (size_t j = static_cast<size_t>(t.idx_next_loc) + 1; j < t.locations.size(); j++) {
                    const int raw = t.locations[j];
                    const int wp = clamp_cell_index(env, raw, "fill_robots_task_seq", i);
                    if (wp < 0 || static_cast<size_t>(wp) >= env->map.size() ||
                        env->map[static_cast<size_t>(wp)] != 0) {
                        continue;
                    }
                    targets_seq.push_back(static_cast<uint32_t>(wp + 1));
                }

                uint32_t d = get_hm().get(robot.node, robot.target);
                for (size_t j = static_cast<size_t>(t.idx_next_loc); j + 1 < t.locations.size(); j++) {
                    const uint32_t s = static_cast<uint32_t>(t.locations[j] + 1);
                    const uint32_t tg = static_cast<uint32_t>(t.locations[j + 1] + 1);
                    Position ps(s, 0);
                    if (!ps.is_valid()) {
                        continue;
                    }
                    d += get_hm().get(get_graph().get_node(ps), tg);
                }
                robot.priority = d;
            }
        }
    }
}

} // namespace straple::bridge::detail
