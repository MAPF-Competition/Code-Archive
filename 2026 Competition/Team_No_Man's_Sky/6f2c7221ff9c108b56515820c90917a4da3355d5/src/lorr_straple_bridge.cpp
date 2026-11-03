#include "lorr_straple_bridge.h"

#include "ActionModel.h"
#include "Plan.h"
#include "SharedEnv.h"
#include "States.h"
#include "Tasks.h"
#include "const.h"

#include <environment/environment.hpp>
#include <environment/graph.hpp>
#include <environment/graph_guidance.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/robot.hpp>
#include <planner/causal_pibt/planner.hpp>
#include <planner/epibt/epibt.hpp>
#include <planner/epibt/epibt_lns.hpp>
#include <planner/epibt/operations.hpp>
#include <planner/epibt/operations_map.hpp>
#include <planner/epibt/pepibt_lns.hpp>
#include <planner/pibt/pibt.hpp>

#include <chrono>
#include <climits>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <unordered_set>

namespace {

bool g_straple_ready = false;

static float straple_action_model_agent_size() {
    static bool inited = false;
    static float v = 1.0f;
    if (!inited) {
        inited = true;
        if (const char *p = std::getenv("LORR_STRAPLE_AGENT_SIZE")) {
            char *endp = nullptr;
            float x = std::strtof(p, &endp);
            if (endp != p && x > 0.f) {
                v = x;
            }
        }
    }
    return v;
}

/** Temp .map file: avoids extending start-kit Grid (see Evaluation_Environment.md). */
static Grid straple_grid_from_env_map(const SharedEnvironment *env) {
    namespace fs = std::filesystem;
    std::random_device rd;
    std::mt19937 gen(rd());
    fs::path path = fs::temp_directory_path() /
                    ("lorr_straple_" + std::to_string(gen()) + "_" + std::to_string(gen()) + ".map");
    const std::string path_str = path.string();
    {
        std::ofstream out(path_str);
        out << "type octile\n"
            << "height " << env->rows << "\n"
            << "width " << env->cols << "\n"
            << "map\n";
        for (int r = 0; r < env->rows; r++) {
            for (int c = 0; c < env->cols; c++) {
                const int id = r * env->cols + c;
                const bool obs = (id >= 0 && static_cast<size_t>(id) < env->map.size() &&
                                  env->map[static_cast<size_t>(id)] != 0);
                out << (obs ? '@' : '.');
            }
            out << '\n';
        }
    }
    Grid grid(path_str);
    std::error_code ec;
    fs::remove(path, ec);
    return grid;
}

static const ::State &lorr_physical_state(const SharedEnvironment *env, int agent) {
    static const ::State k_fallback{};
    if (env == nullptr || agent < 0) {
        return k_fallback;
    }
    const size_t i = static_cast<size_t>(agent);
    if (env->system_states.size() > i) {
        return env->system_states[i];
    }
    if (env->curr_states.size() > i) {
        return env->curr_states[i];
    }
    if (!env->curr_states.empty()) {
        return env->curr_states[0];
    }
    return k_fallback;
}

static int straple_makespan(int agent, int tid, SharedEnvironment *env) {
    auto it = env->task_pool.find(tid);
    if (it == env->task_pool.end()) {
        return INT_MAX;
    }
    const ::Task &t = it->second;
    if (t.locations.empty()) {
        return INT_MAX;
    }
    int start_j = t.idx_next_loc;
    if (start_j < 0) {
        start_j = 0;
    }
    if (static_cast<size_t>(start_j) >= t.locations.size()) {
        return INT_MAX;
    }
    const ::State &st = lorr_physical_state(env, agent);
    int c_loc = st.location;
    int c_ori = st.orientation;
    int dist = 0;
    for (int j = start_j; j < static_cast<int>(t.locations.size()); j++) {
        int loc = t.locations[static_cast<size_t>(j)];
        uint32_t node = straple::get_graph().get_node(
                straple::Position(static_cast<uint32_t>(c_loc + 1), static_cast<uint32_t>(c_ori)));
        dist += static_cast<int>(straple::get_hm().get(node, static_cast<uint32_t>(loc + 1)));
        c_loc = loc;
        c_ori = 0;
    }
    return dist;
}

static bool epibt_desire_ok(uint32_t node, uint32_t desire) {
    const auto &ops = straple::get_operations();
    if (node == 0 || desire >= ops.size()) {
        return false;
    }
    const auto &poses = straple::get_operations_map().get_poses_path(node, desire);
    return poses[0] > 0;
}

static uint32_t epibt_clamp_desire(uint32_t node, uint32_t desire) {
    if (epibt_desire_ok(node, desire)) {
        return desire;
    }
    const auto &ops = straple::get_operations();
    for (uint32_t d = 0; d < ops.size(); d++) {
        if (epibt_desire_ok(node, d)) {
            return d;
        }
    }
    return desire;
}

#if defined(LORR_STRAPLE_USE_STRAPLE_PLANNER) && LORR_STRAPLE_USE_STRAPLE_PLANNER && \
        (LORR_STRAPLE_PLANNER_MODE == 2 || LORR_STRAPLE_PLANNER_MODE == 3)

static straple::Environment g_straple_causal_env;
static straple::CausalPIBT g_straple_causal_pibt;
static bool g_straple_causal_started = false;

static void fill_straple_env_from_shared(SharedEnvironment *src, straple::Environment *dst) {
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
                dst->goal_locations[ui].push_back(pr.first);
            }
        }
    }
    dst->curr_states.resize(static_cast<size_t>(src->num_of_agents));
    for (int i = 0; i < src->num_of_agents; i++) {
        const ::State &st = lorr_physical_state(src, i);
        int loc = st.location >= 0 ? st.location : 0;
        int ori = 0;
        if (st.orientation >= 0 && st.orientation < 4) {
            ori = st.orientation;
        }
        dst->curr_states[static_cast<size_t>(i)] = straple::State(loc, st.timestep, ori);
    }
}

#endif

} // namespace

void straple_lorr_init_if_needed(SharedEnvironment *env, int /*preprocess_time_limit_ms*/) {
    if (env == nullptr || env->rows <= 0 || env->cols <= 0) {
        return;
    }
    if (g_straple_ready) {
        return;
    }
#if defined(LORR_STRAPLE_USE_STRAPLE_PLANNER) && LORR_STRAPLE_USE_STRAPLE_PLANNER
    #if LORR_STRAPLE_PLANNER_MODE == 0
    straple::get_planner_type() = straple::PlannerType::EPIBT;
    #elif LORR_STRAPLE_PLANNER_MODE == 1
    straple::get_planner_type() = straple::PlannerType::PIBT;
    #elif LORR_STRAPLE_PLANNER_MODE == 2
    straple::get_planner_type() = straple::PlannerType::CAUSAL_PIBT;
    #elif LORR_STRAPLE_PLANNER_MODE == 3
    straple::get_planner_type() = straple::PlannerType::PIBT_TF;
    #elif LORR_STRAPLE_PLANNER_MODE == 4
    straple::get_planner_type() = straple::PlannerType::EPIBT_LNS;
    #elif LORR_STRAPLE_PLANNER_MODE == 5
    straple::get_planner_type() = straple::PlannerType::PEPIBT_LNS;
    #endif
#else
    straple::get_planner_type() = straple::PlannerType::DEFAULT;
#endif
#if defined(LORR_STRAPLE_SCHEDULER_GREEDY) && LORR_STRAPLE_SCHEDULER_GREEDY
    straple::get_scheduler_type() = straple::SchedulerType::GREEDY;
#elif defined(LORR_STRAPLE_SCHEDULER_CONST) && LORR_STRAPLE_SCHEDULER_CONST
    straple::get_scheduler_type() = straple::SchedulerType::CONST;
#else
    straple::get_scheduler_type() = straple::SchedulerType::DEFAULT;
#endif
#if defined(LORR_STRAPLE_GRAPH_GUIDANCE_ENABLE) && LORR_STRAPLE_GRAPH_GUIDANCE_ENABLE
    straple::get_graph_guidance_type() = straple::GraphGuidanceType::ENABLE;
#else
    straple::get_graph_guidance_type() = straple::GraphGuidanceType::DISABLE;
#endif

    straple::get_map().load_from_lorr_grid(env->rows, env->cols, env->map);
    straple::get_gg() = straple::GraphGuidance(static_cast<uint32_t>(env->rows), static_cast<uint32_t>(env->cols));
#if defined(LORR_STRAPLE_GRAPH_GUIDANCE_ENABLE) && LORR_STRAPLE_GRAPH_GUIDANCE_ENABLE
    straple::get_gg().set_grid();
#endif
    straple::get_graph() = straple::Graph(straple::get_map(), straple::get_gg());
    straple::get_hm() = straple::HeuristicMatrix(straple::get_graph());
#if defined(LORR_STRAPLE_USE_STRAPLE_PLANNER) && LORR_STRAPLE_USE_STRAPLE_PLANNER && \
        (LORR_STRAPLE_PLANNER_MODE == 0 || LORR_STRAPLE_PLANNER_MODE == 4 || LORR_STRAPLE_PLANNER_MODE == 5)
    straple::init_operations();
    straple::get_operations_map() = straple::OperationsMap(straple::get_graph(), straple::get_operations());
#endif
    g_straple_ready = true;
}

void straple_lorr_schedule_plan(int time_limit_ms, std::vector<int> &proposed_schedule, SharedEnvironment *env) {
    straple_lorr_init_if_needed(env, time_limit_ms);
    if (env == nullptr) {
        return;
    }
    if (static_cast<int>(proposed_schedule.size()) != env->num_of_agents) {
        proposed_schedule.resize(static_cast<size_t>(env->num_of_agents), -1);
    }
    for (int i = 0; i < env->num_of_agents; i++) {
        int v = -1;
        if (static_cast<size_t>(i) < env->curr_task_schedule.size()) {
            v = env->curr_task_schedule[static_cast<size_t>(i)];
        }
        proposed_schedule[static_cast<size_t>(i)] = v;
    }
    if (straple::get_scheduler_type() == straple::SchedulerType::GREEDY) {
        // One task per assignment round: task_pool.agent_assigned is not updated until TaskManager::update_tasks.
        std::unordered_set<int> reserved_tasks;
        for (int i = 0; i < env->num_of_agents; i++) {
            int t = proposed_schedule[static_cast<size_t>(i)];
            if (t >= 0) {
                reserved_tasks.insert(t);
            }
        }
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(1, time_limit_ms));
        auto try_assign = [&](int ag) {
            if (std::chrono::steady_clock::now() > deadline) {
                return;
            }
            if (ag < 0 || ag >= env->num_of_agents) {
                return;
            }
            int best = -1;
            int best_d = INT_MAX;
            for (const auto &kv : env->task_pool) {
                int tid = kv.first;
                const ::Task &lo = kv.second;
                if (reserved_tasks.count(tid) != 0U) {
                    continue;
                }
                if (lo.agent_assigned != -1) {
                    continue;
                }
                int d = straple_makespan(ag, tid, env);
                if (d < best_d) {
                    best_d = d;
                    best = tid;
                }
            }
            if (best >= 0) {
                proposed_schedule[static_cast<size_t>(ag)] = best;
                reserved_tasks.insert(best);
            }
        };
        for (int ag : env->new_freeagents) {
            try_assign(ag);
        }
        for (int ag = 0; ag < env->num_of_agents; ag++) {
            if (proposed_schedule[static_cast<size_t>(ag)] == -1) {
                try_assign(ag);
            }
        }
    }
}

void straple_lorr_path_plan(int time_limit_ms, Plan &plan, SharedEnvironment *env) {
    straple_lorr_init_if_needed(env, time_limit_ms);
    if (env == nullptr) {
        return;
    }
    int elapsed = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                            std::chrono::steady_clock::now() - env->plan_start_time)
                                            .count());
    int lim = time_limit_ms - elapsed - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    if (lim < 1) {
        lim = 1;
    }
    straple::TimePoint end_time = env->plan_start_time + std::chrono::milliseconds(lim);

    std::vector<straple::ActionType> at;

#if defined(LORR_STRAPLE_USE_STRAPLE_PLANNER) && LORR_STRAPLE_USE_STRAPLE_PLANNER && \
        (LORR_STRAPLE_PLANNER_MODE == 2 || LORR_STRAPLE_PLANNER_MODE == 3)
    if (!g_straple_causal_started) {
        fill_straple_env_from_shared(env, &g_straple_causal_env);
        straple::CausalPlanner::init_heuristics(&g_straple_causal_env);
        g_straple_causal_pibt.initialize(&g_straple_causal_env);
        g_straple_causal_started = true;
    }
    fill_straple_env_from_shared(env, &g_straple_causal_env);
    g_straple_causal_pibt.plan(end_time, at, &g_straple_causal_env);
#else
    straple::Robots robots(static_cast<uint32_t>(env->num_of_agents));
    for (int i = 0; i < env->num_of_agents; i++) {
        const ::State &st = lorr_physical_state(env, i);
        const int safe_loc = st.location >= 0 ? st.location : 0;
        uint32_t ori = 0;
        if (st.orientation >= 0 && st.orientation < 4) {
            ori = static_cast<uint32_t>(st.orientation);
        }
        robots[static_cast<uint32_t>(i)].pos =
                straple::Position(static_cast<uint32_t>(safe_loc + 1), ori);
        robots[static_cast<uint32_t>(i)].node = straple::get_graph().get_node(robots[static_cast<uint32_t>(i)].pos);
        int tid = -1;
        if (static_cast<size_t>(i) < env->curr_task_schedule.size()) {
            tid = env->curr_task_schedule[static_cast<size_t>(i)];
        }
        if (tid < 0) {
            robots[static_cast<uint32_t>(i)].task_id = static_cast<uint32_t>(-1);
            robots[static_cast<uint32_t>(i)].priority = static_cast<uint32_t>(-1);
            robots[static_cast<uint32_t>(i)].target = static_cast<uint32_t>(safe_loc + 1);
        } else {
            auto tp_it = env->task_pool.find(tid);
            if (tp_it == env->task_pool.end()) {
                robots[static_cast<uint32_t>(i)].task_id = static_cast<uint32_t>(-1);
                robots[static_cast<uint32_t>(i)].priority = static_cast<uint32_t>(-1);
                robots[static_cast<uint32_t>(i)].target = static_cast<uint32_t>(safe_loc + 1);
            } else {
                const ::Task &t = tp_it->second;
                if (t.locations.empty() || t.idx_next_loc < 0 ||
                    static_cast<size_t>(t.idx_next_loc) >= t.locations.size()) {
                    robots[static_cast<uint32_t>(i)].task_id = static_cast<uint32_t>(-1);
                    robots[static_cast<uint32_t>(i)].priority = static_cast<uint32_t>(-1);
                    robots[static_cast<uint32_t>(i)].target = static_cast<uint32_t>(safe_loc + 1);
                } else {
                    robots[static_cast<uint32_t>(i)].task_id = static_cast<uint32_t>(tid);
                    int loc = t.locations[static_cast<size_t>(t.idx_next_loc)];
                    robots[static_cast<uint32_t>(i)].target = static_cast<uint32_t>(loc + 1);
                    uint32_t d = straple::get_hm().get(robots[static_cast<uint32_t>(i)].node,
                                                        robots[static_cast<uint32_t>(i)].target);
                    for (size_t j = static_cast<size_t>(t.idx_next_loc); j + 1 < t.locations.size(); j++) {
                        uint32_t s = static_cast<uint32_t>(t.locations[j] + 1);
                        uint32_t tg = static_cast<uint32_t>(t.locations[j + 1] + 1);
                        straple::Position ps(s, 0);
                        if (!ps.is_valid()) {
                            continue;
                        }
                        d += straple::get_hm().get(straple::get_graph().get_node(ps), tg);
                    }
                    robots[static_cast<uint32_t>(i)].priority = d;
                }
            }
        }
    }

    #if LORR_STRAPLE_PLANNER_MODE == 1
    {
        straple::PIBT solver(robots, end_time);
        solver.solve();
        at = solver.get_actions();
    }
    #else
    std::vector<uint32_t> epibt_seed(static_cast<size_t>(env->num_of_agents));
    for (int i = 0; i < env->num_of_agents; i++) {
        epibt_seed[static_cast<size_t>(i)] =
                epibt_clamp_desire(robots[static_cast<uint32_t>(i)].node, 0);
    }
    #if LORR_STRAPLE_PLANNER_MODE == 0
    {
        straple::EPIBT solver(robots, end_time, epibt_seed);
        solver.solve();
        at = solver.get_actions();
    }
    #elif LORR_STRAPLE_PLANNER_MODE == 4
    {
        straple::EPIBT_LNS solver(robots, end_time, epibt_seed);
        solver.solve(0xC0FFEEULL);
        at = solver.get_actions();
    }
    #elif LORR_STRAPLE_PLANNER_MODE == 5
    {
        straple::PEPIBT_LNS solver(robots, end_time, epibt_seed);
        solver.solve(0xC0FFEEULL);
        at = solver.get_actions();
    }
    #endif
    #endif
#endif

    int min_plan_steps = static_cast<int>(
                                 static_cast<double>(env->min_planner_communication_time) /
                                 static_cast<double>(env->action_time * env->max_counter)) +
                         1;
    if (min_plan_steps < 1) {
        min_plan_steps = 1;
    }
    plan.actions.assign(static_cast<size_t>(env->num_of_agents), {});
    vector<Action> lo_actions(static_cast<size_t>(env->num_of_agents), W);
    for (int i = 0; i < env->num_of_agents; i++) {
        Action a = W;
        if (i < static_cast<int>(at.size())) {
            switch (at[static_cast<size_t>(i)]) {
                case straple::ActionType::FORWARD:
                    a = FW;
                    break;
                case straple::ActionType::ROTATE:
                    a = CR;
                    break;
                case straple::ActionType::COUNTER_ROTATE:
                    a = CCR;
                    break;
                case straple::ActionType::WAIT:
                    a = W;
                    break;
                default:
                    a = W;
                    break;
            }
        }
        lo_actions[static_cast<size_t>(i)] = a;
    }
#if defined(LORR_STRAPLE_USE_STRAPLE_PLANNER) && LORR_STRAPLE_USE_STRAPLE_PLANNER
    {
        vector<State> prev(static_cast<size_t>(env->num_of_agents));
        for (int i = 0; i < env->num_of_agents; i++) {
            prev[static_cast<size_t>(i)] = lorr_physical_state(env, i);
        }
        int tick = prev.empty() ? 0 : prev[0].timestep;
        Grid grid_lorr = straple_grid_from_env_map(env);
        ActionModelWithRotate model(grid_lorr, straple_action_model_agent_size());
        model.step(prev, lo_actions, tick);
    }
#endif
    for (int i = 0; i < env->num_of_agents; i++) {
        plan.actions[static_cast<size_t>(i)].assign(static_cast<size_t>(min_plan_steps), lo_actions[static_cast<size_t>(i)]);
    }
}
