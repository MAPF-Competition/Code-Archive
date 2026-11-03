// WPPL LaCAM2 adapter — compiled inside the wppl_lacam2 library so it has
// clean access to wppl:: namespace types. Exposes a C-style API used by
// our src/MAPFPlanner.cpp without forcing wppl headers into our framework's
// translation units (which collide with our own Grid.h, Logger.h, etc.).

#include "LaCAM2/LaCAM2Solver.hpp"
#include "util/HeuristicTable.h"
#include "SharedEnv.h"
#include "States.h"
#include "Tasks.h"
#include "ActionModel.h"
#include "Grid.h"
#include "nlohmann/json.hpp"

#include <memory>
#include <vector>
#include <cstdint>
#include <utility>

namespace {
std::unique_ptr<wppl::SharedEnvironment> g_wenv;
std::shared_ptr<wppl::HeuristicTable> g_ht;
std::shared_ptr<std::vector<float>> g_map_weights;
std::unique_ptr<wppl::LaCAM2::LaCAM2Solver> g_solver;
nlohmann::json g_config;
bool g_init_failed = false;
}

extern "C" {

// Initialize the WPPL solver. Returns 1 on success, 0 on failure.
// rows × cols map laid out row-major. agent_count is fixed for the run.
int wppl_adapter_init(
    int rows, int cols, int num_agents,
    const int* map_data,           // [rows*cols]
    const char* map_name)
{
    try {
        g_wenv = std::make_unique<wppl::SharedEnvironment>();
        g_wenv->cols = cols;
        g_wenv->rows = rows;
        g_wenv->num_of_agents = num_agents;
        g_wenv->map.assign(map_data, map_data + (size_t)rows * cols);
        g_wenv->map_name = map_name ? map_name : "";
        g_wenv->curr_timestep = 0;

        g_map_weights = std::make_shared<std::vector<float>>(
            (size_t)rows * cols * 5, 1.0f);

        g_ht = std::make_shared<wppl::HeuristicTable>(g_wenv.get(), g_map_weights, true);
        g_ht->compute_weighted_heuristics();

        g_config = {
            {"seed", 0},
            {"use_external_executor", true},
            {"planning_window", -1},
            {"execution_window", 1},
            {"disable_agent_goals", false},
            {"disable_agent_strategy", "no_disable"},
            {"tabu_locs_fp", ""},
            {"use_orient_in_heuristic", true},
            {"use_slow_executor", false},
            {"consider_rotation", true},
            {"order_strategy", "default"},
            {"SUO", {
                {"vertex_collision_cost", 1.0},
                {"iterations", 0},
                {"max_expanded", 1000000},
                {"window", 50},
                {"h_weight", 1.0}
            }}
        };

        g_solver = std::make_unique<wppl::LaCAM2::LaCAM2Solver>(
            g_ht, g_wenv.get(), g_map_weights,
            num_agents, false, 1000000, g_config);
        g_solver->initialize(*g_wenv);
        return 1;
    } catch (...) {
        g_init_failed = true;
        return 0;
    }
}

// Sync inputs from the LoRR framework into wppl's env, then call the planner.
// On success, paths_flat is filled with [agent0_t0_loc, agent0_t1_loc, ..., agent0_T_loc, agent1_t0_loc, ...]
// path_lengths[i] gives how many states agent i has.
// Returns max path length (timesteps) on success, 0 on failure.
int wppl_adapter_plan(
    int curr_timestep,
    int system_timestep,
    const int* curr_locations,    // [num_agents]
    const int* curr_orientations, // [num_agents]
    const int* sys_locations,     // [num_agents]
    const int* sys_orientations,  // [num_agents]
    const int* goal_locs,         // [num_agents] — first goal cell, -1 if none
    int* out_path_lengths,        // [num_agents]
    int* out_path_locs,           // pre-allocated [num_agents * max_steps]
    int max_steps_per_agent)
{
    if (!g_solver || g_init_failed) return 0;
    (void)system_timestep; (void)sys_locations; (void)sys_orientations;

    int N = g_wenv->num_of_agents;
    g_wenv->curr_timestep = curr_timestep;

    // wppl::SharedEnvironment only has curr_states + goal_locations.
    g_wenv->curr_states.resize(N);
    g_wenv->goal_locations.assign(N, std::vector<std::pair<int,int>>{});
    for (int i = 0; i < N; i++) {
        // Use system positions for the planner — they're the actual agent
        // positions after delays, not the optimistic predicted positions.
        g_wenv->curr_states[i].location = sys_locations[i];
        g_wenv->curr_states[i].orientation = sys_orientations[i];
        g_wenv->curr_states[i].timestep = system_timestep;
        // WPPL asserts goal_locations[i].size() > 0; substitute current loc as goal.
        int g = (goal_locs[i] >= 0) ? goal_locs[i] : sys_locations[i];
        g_wenv->goal_locations[i].push_back({g, 0});
    }

    try { g_solver->plan(*g_wenv); }
    catch (...) { return 0; }

    if ((int)g_solver->paths.size() < N) return 0;

    int max_len = 0;
    for (int i = 0; i < N; i++) {
        int len = (int)g_solver->paths[i].size();
        if (len > max_steps_per_agent) len = max_steps_per_agent;
        out_path_lengths[i] = len;
        for (int t = 0; t < len; t++) {
            out_path_locs[i * max_steps_per_agent + t] = g_solver->paths[i][t].location;
        }
        if (len > max_len) max_len = len;
    }
    return max_len;
}

void wppl_adapter_set_skip_replan(int skip)
{
    if (g_solver) g_solver->need_replan = skip ? false : true;
}

} // extern "C"
