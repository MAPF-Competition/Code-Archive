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
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

namespace straple::bridge::detail {

[[nodiscard]] float action_model_agent_size() {
    // Magic static: инициализация из env ровно один раз, thread-safe (раньше был
    // ручной static bool inited + static v → data race при конкурентном первом
    // вызове из scheduler-worker/planner/executor).
    static const float value = []() {
        if (const char *p = std::getenv("LORR_STRAPLE_AGENT_SIZE")) {
            char *endp = nullptr;
            const float x = std::strtof(p, &endp);
            if (endp != p && x > 0.f) {
                return x;
            }
        }
        return 1.0f;
    }();
    return value;
}

namespace {

// Строит стартер-китовый Grid из env через временный .map (Grid умеет читать
// только из файла). Дорого (диск round-trip) — вызывается ровно один раз из
// cached_grid_from_shared_env, карта статична за прогон.
[[nodiscard]] Grid build_grid_from_shared_env(const SharedEnvironment *env) {
    namespace fs = std::filesystem;
    std::random_device rd;
    std::mt19937 gen(rd());
    fs::path path = fs::temp_directory_path() /
                    ("straple_grid_" + std::to_string(gen()) + "_" + std::to_string(gen()) + ".map");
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

} // namespace

Grid &cached_grid_from_shared_env(const SharedEnvironment *env) {
    // Карта неизменна за прогон → строим Grid один раз (magic static, thread-safe)
    // и переиспользуем. ActionModelWithRotate читает Grid как const&, конкурентное
    // чтение из нескольких plan-потоков безопасно. Возврат non-const Grid& —
    // требование ctor ActionModelWithRotate(Grid&, float), хотя модель не мутирует.
    static Grid cached = build_grid_from_shared_env(env);
    return cached;
}

void assert_epibt_robots_graph_ok(const Robots &robots) {
    for (uint32_t i = 0; i < robots.size(); i++) {
        ASSERT(robots[i].node != 0, 2, "assert_epibt_robots_graph_ok: robot " + std::to_string(i) + " has invalid node 0 (bridge clamp/graph bug)");
    }
}

void epibt_first_primitives_from_horizon(const std::vector<std::vector<ActionType>> &horizon, int num_agents,
        std::vector<ActionType> &at) {
    at.assign(static_cast<size_t>(num_agents), ActionType::WAIT);
    for (int i = 0; i < num_agents; i++) {
        const size_t ui = static_cast<size_t>(i);
        if (ui < horizon.size() && !horizon[ui].empty()) {
            at[ui] = horizon[ui][0];
        }
    }
}

void straple_actions_to_lorr(const std::vector<ActionType> &at, int num_agents, std::vector<::Action> &out) {
    out.assign(static_cast<size_t>(num_agents), W);
    for (int i = 0; i < num_agents; i++) {
        if (i < static_cast<int>(at.size())) {
            out[static_cast<size_t>(i)] = straple_action_type_to_lorr(at[static_cast<size_t>(i)]);
        }
    }
}

void fill_plan_with_waits_after_first(const std::vector<::Action> &first_col, int min_plan_steps, Plan &plan,
        int num_agents) {
    for (int i = 0; i < num_agents; i++) {
        plan.actions[static_cast<size_t>(i)].clear();
        plan.actions[static_cast<size_t>(i)].push_back(first_col[static_cast<size_t>(i)]);
        for (int s = 1; s < min_plan_steps; s++) {
            plan.actions[static_cast<size_t>(i)].push_back(W);
        }
    }
}

[[nodiscard]] ::Action straple_action_type_to_lorr(ActionType x) {
    switch (x) {
        case ActionType::FORWARD:
            return FW;
        case ActionType::ROTATE:
            return CR;
        case ActionType::COUNTER_ROTATE:
            return CCR;
        case ActionType::WAIT:
            return W;
        default:
            return W;
    }
}

void fill_plan_from_epibt_horizon(const std::vector<std::vector<ActionType>> &horizon, int min_plan_steps, Plan &plan,
        int num_agents) {
    plan.actions.assign(static_cast<size_t>(num_agents), {});
    for (int i = 0; i < num_agents; i++) {
        const size_t ui = static_cast<size_t>(i);
        std::vector<ActionType> row;
        if (ui < horizon.size()) {
            row = horizon[ui];
        }
        for (int s = 0; s < min_plan_steps; s++) {
            if (s < static_cast<int>(row.size())) {
                plan.actions[ui].push_back(straple_action_type_to_lorr(row[static_cast<size_t>(s)]));
            } else {
                plan.actions[ui].push_back(W);
            }
        }
    }
}

} // namespace straple::bridge::detail
