#include <Entry.h>
#include <chrono>
#include <vector>
#include "const.h"
#include "planner.h"

#ifdef HAVE_WPPL_LACAM2
#include "wppl_adapter.h"
#endif

namespace {

#ifdef HAVE_WPPL_LACAM2

// WPPL disabled on eval server until SIGABRT root cause is fixed.
// Setting MIN > MAX makes the gating predicate always false; init still skipped.
constexpr int WPPL_MIN_AGENTS = 1000000;
constexpr int WPPL_MAX_AGENTS = 0;

bool g_wppl_initialized = false;
bool g_wppl_init_failed = false;
int g_max_steps = 64;
std::vector<int> g_path_locs;
std::vector<int> g_path_lens;
std::vector<int> g_curr_locs, g_curr_oris, g_sys_locs, g_sys_oris, g_goal_locs;

inline int direction_from_to(int from, int to, int cols)
{
    if (from == to) return -1;
    int diff = to - from;
    if (diff == 1) return 0;
    if (diff == cols) return 1;
    if (diff == -1) return 2;
    if (diff == -cols) return 3;
    return -1;
}

inline void append_rotations(std::vector<Action>& acts, int cur, int tgt)
{
    if (cur == tgt) return;
    int d = (tgt - cur + 4) % 4;
    if (d == 1) acts.push_back(Action::CR);
    else if (d == 3) acts.push_back(Action::CCR);
    else if (d == 2) { acts.push_back(Action::CR); acts.push_back(Action::CR); }
}

bool try_wppl_plan(Plan& plan, SharedEnvironment* env, int min_plan_steps)
{
    int N = env->num_of_agents;
    if (N < WPPL_MIN_AGENTS || N > WPPL_MAX_AGENTS) return false;

    if (!g_wppl_initialized) return false;
    (void)min_plan_steps;

    for (int i = 0; i < N; i++) {
        g_curr_locs[i] = env->curr_states[i].location;
        g_curr_oris[i] = env->curr_states[i].orientation;
        g_sys_locs[i]  = env->system_states[i].location;
        g_sys_oris[i]  = env->system_states[i].orientation;
        g_goal_locs[i] = (i < (int)env->goal_locations.size()
                          && !env->goal_locations[i].empty())
                       ? env->goal_locations[i].front().first : -1;
    }

    int max_len = wppl_adapter_plan(
        env->curr_timestep, env->system_timestep,
        g_curr_locs.data(), g_curr_oris.data(),
        g_sys_locs.data(), g_sys_oris.data(),
        g_goal_locs.data(),
        g_path_lens.data(), g_path_locs.data(), g_max_steps);
    if (max_len < 2) return false;

    plan.actions.assign(N, std::vector<Action>{});
    int cols = env->cols;
    std::vector<int> ori(N);
    for (int i = 0; i < N; i++) ori[i] = env->curr_states[i].orientation;

    for (int t = 1; t < max_len; t++) {
        for (int i = 0; i < N; i++) {
            int len_i = g_path_lens[i];
            if (t >= len_i) { plan.actions[i].push_back(Action::W); continue; }
            int from = g_path_locs[(size_t)i * g_max_steps + (t - 1)];
            int to   = g_path_locs[(size_t)i * g_max_steps + t];
            if (from == to) { plan.actions[i].push_back(Action::W); continue; }
            int d = direction_from_to(from, to, cols);
            if (d < 0) { plan.actions[i].push_back(Action::W); continue; }
            append_rotations(plan.actions[i], ori[i], d);
            ori[i] = d;
            plan.actions[i].push_back(Action::FW);
        }
        int min_len = INT_MAX;
        for (int i = 0; i < N; i++) min_len = std::min(min_len, (int)plan.actions[i].size());
        if (min_len >= min_plan_steps) break;
    }

    int max_act_len = 0;
    for (int i = 0; i < N; i++) max_act_len = std::max(max_act_len, (int)plan.actions[i].size());
    for (int i = 0; i < N; i++)
        while ((int)plan.actions[i].size() < max_act_len) plan.actions[i].push_back(Action::W);
    return max_act_len >= 1;
}

#endif // HAVE_WPPL_LACAM2

} // namespace

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit
              - (int)std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count()
              - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::initialize(limit, env);

#ifdef HAVE_WPPL_LACAM2
    // Bring WPPL up during preprocessing (30s budget) so the first plan call
    // doesn't time out building heuristic tables.
    int N = env->num_of_agents;
    if (N >= WPPL_MIN_AGENTS && N <= WPPL_MAX_AGENTS) {
        std::vector<int> map_int(env->map.begin(), env->map.end());
        if (wppl_adapter_init(env->rows, env->cols, N, map_int.data(),
                              env->map_name.c_str())) {
            g_wppl_initialized = true;
            int min_plan_steps_for_init = (env->num_of_agents <= 400) ? 30 : 4;
            g_max_steps = std::max(min_plan_steps_for_init * 2 + 8, 32);
            g_path_locs.resize((size_t)N * g_max_steps);
            g_path_lens.resize(N);
            g_curr_locs.resize(N); g_curr_oris.resize(N);
            g_sys_locs.resize(N);  g_sys_oris.resize(N);
            g_goal_locs.resize(N);
        } else {
            g_wppl_init_failed = true;
        }
    }
#endif
}

void MAPFPlanner::plan(int time_limit, Plan & plan)
{
    int limit = time_limit
              - (int)std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count()
              - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    int min_plan_steps = (env->num_of_agents <= 400)
        ? (int)(env->min_planner_communication_time / env->action_time)
        : (int)(env->min_planner_communication_time / (env->action_time * env->max_counter)) + 1;

#ifdef HAVE_WPPL_LACAM2
    if (try_wppl_plan(plan, env, min_plan_steps)) return;
#endif

    DefaultPlanner::plan(limit, plan.actions, env, min_plan_steps);
}
