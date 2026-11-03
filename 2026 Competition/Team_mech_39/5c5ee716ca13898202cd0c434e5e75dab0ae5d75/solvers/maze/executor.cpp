#include "maze/executor.hpp"

#include <unordered_map>
#include <list>
#include <vector>

namespace maze {
namespace {

std::unordered_map<int, std::list<int>> g_dependency;
std::unordered_map<int, std::list<int>> g_dependency_next;

std::vector<int> g_prev_location;
std::vector<State> g_predicted;
int g_window = 1;
bool g_first = true;

}

void execute_initialize(int , SharedEnvironment* env) {

    int denom = env->action_time * env->max_counter;
    if (denom <= 0) denom = 1;
    g_window = (int)(env->min_planner_communication_time / denom) + 1;
    if (g_window < 1) g_window = 1;
    g_prev_location.assign(env->num_of_agents, -1);
    g_dependency.clear();
    g_dependency_next.clear();
    g_predicted.clear();
    g_first = true;
}

std::vector<State> execute_process_new_plan(int , Plan& plan_struct,
                                            std::vector<std::vector<Action>>& staged_actions,
                                            SharedEnvironment* env) {
    const int N = env->num_of_agents;
    if ((int)g_predicted.size() != N) g_predicted = env->system_states;
    if ((int)staged_actions.size() != N) staged_actions.resize(N);
    if ((int)g_prev_location.size() != N) g_prev_location.assign(N, -1);

    if (g_first) {
        for (int i = 0; i < N; i++) {
            int loc = env->curr_states[i].location;
            if (g_dependency.find(loc) == g_dependency.end()) g_dependency[loc].push_back(i);
        }
        g_first = false;
    }

    for (int i = 0; i < N; i++) g_prev_location[i] = env->system_states[i].location;

    const int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>>& plan = plan_struct.actions;

    int horizon = 0;
    if (!plan.empty()) horizon = (int)plan[0].size();
    if (horizon > g_window) horizon = g_window;

    {
        std::vector<State> pred = g_predicted;
        for (int t = 0; t < horizon; t++) {
            for (int i = 0; i < (int)plan.size() && i < N; i++) {
                if (t >= (int)plan[i].size()) continue;
                Action a = plan[i][t];
                int new_loc = pred[i].location;
                int new_ori = pred[i].orientation;
                if (a == Action::FW) {
                    if (new_ori >= 0 && new_ori < 4) new_loc = new_loc + moves[new_ori];
                    g_dependency[new_loc].push_back(i);
                } else if (a == Action::CR) {
                    new_ori = (new_ori + 1) % 4;
                } else if (a == Action::CCR) {
                    new_ori = (new_ori - 1 + 4) % 4;
                }
                pred[i].location = new_loc;
                pred[i].orientation = new_ori;
                pred[i].timestep += 1;
                if (a != Action::NA && a != Action::W) staged_actions[i].push_back(a);
            }
        }
    }

    std::vector<int> action_index(N, 0);
    std::vector<State> cur = env->system_states;
    g_dependency_next.clear();

    for (int t = 0; t < g_window; t++) {
        std::vector<State> pre = cur;
        for (int i = 0; i < N; i++) {
            if ((int)staged_actions[i].size() <= action_index[i]) { cur[i].timestep++; continue; }
            Action a = staged_actions[i][action_index[i]];
            int loc = cur[i].location;
            int ori = cur[i].orientation;
            int new_loc = loc, new_ori = ori;

            auto itc = g_dependency.find(loc);
            bool is_front = (itc != g_dependency.end() && !itc->second.empty() && itc->second.front() == i);

            if (a == Action::FW) {
                int nxt = (ori >= 0 && ori < 4) ? loc + moves[ori] : loc;
                auto itn = g_dependency.find(nxt);
                bool clear = (itn == g_dependency.end() || itn->second.empty() || itn->second.front() == i);
                if (is_front && clear) { new_loc = nxt; action_index[i]++; }

            } else if (a == Action::CR) {
                new_ori = (ori + 1) % 4; action_index[i]++;
            } else if (a == Action::CCR) {
                new_ori = (ori - 1 + 4) % 4; action_index[i]++;
            } else {
                action_index[i]++;
            }
            cur[i].location = new_loc;
            cur[i].orientation = new_ori;
        }

        for (int i = 0; i < N; i++) {
            if (t == 0) g_dependency_next[pre[i].location].push_back(i);
            if (pre[i].location != cur[i].location) {
                auto it = g_dependency.find(pre[i].location);
                if (it != g_dependency.end() && !it->second.empty() && it->second.front() == i)
                    it->second.pop_front();
                g_dependency_next[cur[i].location].push_back(i);
            }
        }
    }

    for (int i = 0; i < N; i++) {
        if (action_index[i] < (int)staged_actions[i].size())
            staged_actions[i].resize(action_index[i]);
    }

    g_predicted = cur;
    g_dependency = g_dependency_next;
    return g_predicted;
}

namespace {

bool decide(int i, std::vector<ExecutionCommand>& cmd, SharedEnvironment* env) {
    if (env->staged_actions[i].empty()) { cmd[i] = ExecutionCommand::STOP; return false; }
    if (env->staged_actions[i].front() != Action::FW) { cmd[i] = ExecutionCommand::GO; return false; }
    const int moves[4] = {1, env->cols, -1, -env->cols};
    int loc = env->system_states[i].location;
    int ori = env->system_states[i].orientation;
    int nxt = (ori >= 0 && ori < 4) ? loc + moves[ori] : loc;
    auto it = g_dependency.find(nxt);
    if (it == g_dependency.end() || it->second.empty() || it->second.front() == i) {
        cmd[i] = ExecutionCommand::GO; return true;
    }
    cmd[i] = ExecutionCommand::STOP; return false;
}
}

void execute_next_command(int , std::vector<ExecutionCommand>& agent_command,
                          SharedEnvironment* env) {
    const int N = (int)env->system_states.size();
    if ((int)g_prev_location.size() != N) g_prev_location.assign(N, -1);

    for (int i = 0; i < N; i++) {
        int prev = g_prev_location[i];
        int cur = env->system_states[i].location;
        auto it = g_dependency.find(prev);
        if (prev != cur && it != g_dependency.end() && !it->second.empty() && it->second.front() == i) {
            it->second.pop_front();
            g_prev_location[i] = cur;
        }
    }
    for (int i = 0; i < N; i++) decide(i, agent_command, env);
}

}
