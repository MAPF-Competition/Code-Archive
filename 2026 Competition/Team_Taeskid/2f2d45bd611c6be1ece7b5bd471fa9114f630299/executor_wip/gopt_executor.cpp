#include "gopt_executor.hpp"

#include <unordered_map>
#include <unordered_set>
#include <list>
#include <vector>
#include <cstdlib>
#include <cstring>

namespace GExec {

// ----- TPG state (mirrors the default executor's data) -----
static std::unordered_map<int, std::list<int>> tpg;       // location -> planned visiting order
static std::unordered_map<int, std::list<int>> temp_tpg;  // scratch for process_new_plan
static std::vector<int> previous_locations;               // last committed location per agent
static std::vector<State> predicted_states;
static int window_size = 1;
static bool first_execution = true;

// ----- config -----
// LORR_EXEC selects executor behaviour:
//   unset / "default"        -> DefaultPlanner MCP (GExec not used at all)
//   "mcp"                    -> GExec, no bypass, no delay-aware prediction (parity test)
//   "switch" / "btpg"        -> GExec + switchable bypass
//   "predict"                -> GExec + delay-aware prediction
//   "combined" / "both"      -> GExec + bypass + delay-aware prediction
static int  g_init   = 0;     // parsed yet?
static bool g_gexec  = false; // route to GExec at all?
static bool g_bypass = false; // switchable bypass in next_command
static bool g_predict= false; // delay-aware prediction in process_new_plan
static void parse() {
    if (g_init) return;
    g_init = 1;
    const char* s = std::getenv("LORR_EXEC");
    if (!s) return;
    if (std::strcmp(s, "switch") == 0 || std::strcmp(s, "btpg") == 0) {
        g_gexec = true; g_bypass = true;
    } else if (std::strcmp(s, "predict") == 0) {
        g_gexec = true; g_predict = true;
    } else if (std::strcmp(s, "combined") == 0 || std::strcmp(s, "both") == 0) {
        g_gexec = true; g_bypass = true; g_predict = true;
    } else if (std::strcmp(s, "mcp") == 0) {
        g_gexec = true; // GExec parity, no enhancements
    }
    // "default" / anything else -> leave all false (DefaultPlanner)
}
bool enabled()          { parse(); return g_gexec; }
static bool bypass_on() { parse(); return g_bypass; }
static bool predict_on(){ parse(); return g_predict; }

void execute_initialize(int preprocess_time_limit, SharedEnvironment* env) {
    parse();
    window_size = (int)env->min_planner_communication_time /
                  (env->action_time * env->max_counter) + 1;
    previous_locations.assign(env->num_of_agents, -1);
    tpg.clear();
    temp_tpg.clear();
    predicted_states.clear();
    first_execution = true;
}

// IDENTICAL to the default executor: stage windowed actions, build the TPG, run a
// no-delay MCP simulation to trim to what is actually reachable this window, and
// return the predicted states for the next planning episode. (Keeps the staged
// actions a valid prefix of plan, satisfying validate_staged_actions_prefix.)
std::vector<State> execute_process_new_plan(int sync_time_limit, Plan& plan_struct,
        std::vector<std::vector<Action>>& staged_actions, SharedEnvironment* env) {
    if ((int)predicted_states.size() != env->num_of_agents)
        predicted_states = env->system_states;

    if (first_execution) {
        for (int i = 0; i < env->num_of_agents; i++) {
            if (tpg.find(env->curr_states[i].location) == tpg.end())
                tpg[env->curr_states[i].location].push_back(i);
        }
        first_execution = false;
    }

    for (int i = 0; i < env->num_of_agents; i++)
        previous_locations[i] = env->system_states[i].location;

    auto curr_states = predicted_states;
    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>>& plan = plan_struct.actions;

    // append windowed actions + record planned visiting order into tpg
    for (int t = 0; t < (int)plan[0].size() && t < window_size; t++) {
        for (int i = 0; i < (int)plan.size(); i++) {
            int nl = curr_states[i].location;
            int no = curr_states[i].orientation;
            if (plan[i][t] == Action::FW) {
                nl = nl + moves[curr_states[i].orientation];
                tpg[nl].push_back(i);
            } else if (plan[i][t] == Action::CR) {
                no = (curr_states[i].orientation + 1) % 4;
            } else if (plan[i][t] == Action::CCR) {
                no = (curr_states[i].orientation - 1) % 4;
                if (no == -1) no = 3;
            }
            curr_states[i].location = nl;
            curr_states[i].orientation = no;
            curr_states[i].timestep += 1;
            if (plan[i][t] != Action::NA && plan[i][t] != Action::W)
                staged_actions[i].push_back(plan[i][t]);
        }
    }

    // MCP sim over the window to trim unreachable staged actions and predict the
    // states the planner will start its next plan from. Default mode assumes no
    // delays; delay-aware mode (predict_on) holds currently-delayed robots in
    // place so the planner starts from their true (stuck) positions instead of
    // optimistically-advanced ones.
    const bool predict = predict_on();
    std::vector<int> action_index(env->num_of_agents, 0);
    curr_states = env->system_states;
    temp_tpg.clear();
    for (int t = 0; t < window_size; t++) {
        auto pre_states = curr_states;
        for (int i = 0; i < env->num_of_agents; i++) {
            if (predict && env->system_states[i].delay.inDelay) {
                // delayed robot keeps waiting through this short window
                curr_states[i].timestep++;
                continue;
            }
            if ((int)staged_actions[i].size() <= action_index[i]) {
                curr_states[i].timestep++;
                continue;
            }
            Action a = staged_actions[i][action_index[i]];
            int cl = curr_states[i].location;
            int co = curr_states[i].orientation;
            int nl = cl, no = co;
            // (mirror default executor exactly; release build has NDEBUG so its
            //  asserts are no-ops and it proceeds regardless of TPG front state)
            if (a == Action::FW) {
                nl = cl + moves[co];
                if (!tpg[nl].empty() && tpg[nl].front() == i)
                    action_index[i]++;
                else
                    nl = cl; // blocked by dependency
            } else if (a == Action::CR) {
                no = (co + 1) % 4; action_index[i]++;
            } else if (a == Action::CCR) {
                no = (co - 1) % 4; if (no == -1) no = 3; action_index[i]++;
            }
            curr_states[i].location = nl;
            curr_states[i].orientation = no;
        }
        for (int i = 0; i < env->num_of_agents; i++) {
            if (t == 0) temp_tpg[pre_states[i].location].push_back(i);
            if (pre_states[i].location != curr_states[i].location) {
                // mirror default: pop the front of the previous cell on move
                if (!tpg[pre_states[i].location].empty())
                    tpg[pre_states[i].location].pop_front();
                temp_tpg[curr_states[i].location].push_back(i);
            }
        }
    }
    for (int i = 0; i < env->num_of_agents; i++)
        if (action_index[i] < (int)staged_actions[i].size())
            staged_actions[i].resize(action_index[i]);

    predicted_states = curr_states;
    tpg = temp_tpg;
    return predicted_states;
}

// Per-tick GO/STOP. Default MCP, plus optional switchable bypass of delayed
// predecessors at contested cells.
void execute_next_command(int exec_time_limit,
        std::vector<ExecutionCommand>& agent_command, SharedEnvironment* env) {
    const int N = (int)env->system_states.size();
    int moves[4] = {1, env->cols, -1, -env->cols};

    // 1) update tpg: pop agents that have committed a move since last tick
    for (int i = 0; i < N; i++) {
        int prev = previous_locations[i];
        int curr = env->system_states[i].location;
        if (prev != curr && !tpg[prev].empty() && tpg[prev].front() == i) {
            tpg[prev].pop_front();
            previous_locations[i] = curr;
        }
    }

    const bool use_bypass = bypass_on();

    // occupancy + reservation sets (for collision-safe bypass)
    std::unordered_set<int> reserved;       // cells an agent will enter this tick
    std::unordered_set<int> occupied;       // cells physically occupied right now
    if (use_bypass) {
        reserved.reserve(N * 2);
        occupied.reserve(N * 2);
        for (int k = 0; k < N; k++) {
            const State& sk = env->system_states[k];
            occupied.insert(sk.location);
            // a robot mid-traversal (counter>0 on a FW) is ENTERING its next cell
            // even though its location is still the origin; that target cell must
            // be treated as occupied so a bypass never collides with it.
            if (sk.counter.count > 0 && sk.current_action == Action::FW)
                occupied.insert(sk.location + moves[sk.orientation]);
        }
    }

    // 2) per-agent command
    for (int i = 0; i < N; i++) {
        if (env->staged_actions[i].empty()) {
            agent_command[i] = ExecutionCommand::STOP;
            continue;
        }
        Action front = env->staged_actions[i].front();
        if (front != Action::FW) {
            // rotation / wait-in-place: no cell claim
            agent_command[i] = ExecutionCommand::GO;
            continue;
        }
        int cl = env->system_states[i].location;
        int co = env->system_states[i].orientation;
        int nl = cl + moves[co];
        int owner = tpg[nl].empty() ? -1 : tpg[nl].front();

        if (owner == -1 || owner == i) {
            agent_command[i] = ExecutionCommand::GO;
            if (use_bypass) reserved.insert(nl);
            continue;
        }

        // blocked by agent `owner`. try switchable bypass.
        if (use_bypass && env->staged_actions[i].size() > 0 &&
            !env->system_states[i].delay.inDelay) {
            int j = owner;
            bool j_delayed = env->system_states[j].delay.inDelay;
            bool cell_empty = occupied.find(nl) == occupied.end();   // no robot physically there
            bool free_cell  = reserved.find(nl) == reserved.end();   // not claimed this tick
            if (j_delayed && cell_empty && free_cell) {
                // promote i to the front of tpg[nl] (pass the delayed predecessor)
                std::list<int>& q = tpg[nl];
                for (auto it = q.begin(); it != q.end(); ++it) {
                    if (*it == i) { q.erase(it); break; }
                }
                q.push_front(i);
                agent_command[i] = ExecutionCommand::GO;
                reserved.insert(nl);
                continue;
            }
        }
        agent_command[i] = ExecutionCommand::STOP;
    }
}

} // namespace GExec
