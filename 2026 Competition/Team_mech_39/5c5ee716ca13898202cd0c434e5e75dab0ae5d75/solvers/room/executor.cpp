#include "room/executor.hpp"

#include <unordered_map>
#include <unordered_set>
#include <list>
#include <vector>
#include <string>
#include <algorithm>
#include <iterator>
#include <utility>
#include <cctype>
#include <cstdint>
#include <cstdlib>

namespace room {
namespace {

std::unordered_map<int, std::list<int>> g_dependency;
std::unordered_map<int, std::list<int>> g_dependency_next;

std::vector<int> g_prev_location;
std::vector<State> g_predicted;
int g_window = 1;
bool g_first = true;

int g_rows = 0, g_cols = 0;
int g_map_sz = 0;
const std::vector<int>* g_map = nullptr;
std::vector<char> g_is_door;
std::vector<int> g_doors;

int g_mode = 2;
bool g_portal_ready = false;
bool g_switch_on = false;
bool g_switch_relaxed = false;
bool g_shadow_guard = true;
int g_max_pairs = 64;
float g_delay_decay = 0.95f;

std::vector<float> g_door_delay;
std::unordered_set<uint64_t> g_switch_pairs;

std::vector<int> g_occ, g_incoming, g_claim;
int g_occ_s = 0, g_in_s = 0, g_cl_s = 0;

inline int env_int(const char* k, int d) { const char* v = std::getenv(k); return v ? std::atoi(v) : d; }
inline bool env_flag(const char* k, bool d) { const char* v = std::getenv(k); return v ? (std::atoi(v) != 0) : d; }

inline int cell_at(int r, int c) { return r * g_cols + c; }
inline bool in_grid(int r, int c) { return r >= 0 && r < g_rows && c >= 0 && c < g_cols; }
inline bool cell_free(int loc) { return g_map && loc >= 0 && loc < (int)g_map->size() && (*g_map)[loc] == 0; }

inline int step_cell(int loc, int ori) {
    if (loc < 0 || loc >= g_map_sz) return -1;
    int r = loc / g_cols, c = loc % g_cols;
    if (ori == 0) c++;
    else if (ori == 1) r++;
    else if (ori == 2) c--;
    else if (ori == 3) r--;
    else return -1;
    if (!in_grid(r, c)) return -1;
    return cell_at(r, c);
}

inline uint64_t enc3(int door, int a, int b) {
    return ((uint64_t)(uint32_t)door << 40) | ((uint64_t)(uint32_t)a << 20) | (uint64_t)(uint32_t)b;
}
inline uint64_t enc2(int a, int b, int N) {
    return (uint64_t)(uint32_t)a * (uint64_t)(N + 1) + (uint64_t)(uint32_t)b;
}

void portal_setup(SharedEnvironment* env) {
    g_portal_ready = false;
    g_switch_on = false;
    g_switch_relaxed = false;
    g_doors.clear();
    g_is_door.clear();
    g_door_delay.clear();
    g_switch_pairs.clear();
    if (env == nullptr) return;
    if (std::getenv("ROOM_BTPG_OFF")) return;
    {
        const char* m = std::getenv("ROOM_MODE");
        if (m) {
            std::string s = m;
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c){ return (char)std::tolower(c); });
            if (!s.empty() && s != "flex_btpg" && s != "flex") return;
        }
    }
    g_rows = env->rows;
    g_cols = env->cols;
    if (g_rows < 3 || g_cols < 3) return;
    g_map_sz = g_rows * g_cols;
    if ((int)env->map.size() != g_map_sz) return;
    if (env->num_of_agents <= 0 || env->num_of_agents >= (1 << 20)) return;
    g_map = &env->map;

    g_mode = 2;
    {
        const char* mm = std::getenv("ROOM_BTPG_MODE");
        std::string s = mm ? mm : "pair";
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c){ return (char)std::tolower(c); });
        if (s == "off") g_mode = 0;
        else if (s == "fixed") g_mode = 1;
        else if (s == "pair") g_mode = 2;
        else if (s == "maxlite" || s == "max-lite" || s == "maxl") g_mode = 3;
        else if (s == "max") g_mode = 4;
        else g_mode = 2;
    }
    if (g_mode == 0) return;

    g_max_pairs = env_int("ROOM_BTPG_MAX_PAIRS", 64);
    if (g_max_pairs < 0) g_max_pairs = 0;
    g_shadow_guard = env_flag("ROOM_BTPG_SHADOW_GUARD", true);

    g_is_door.assign(g_map_sz, 0);
    auto free_at = [&](int loc) {
        return loc >= 0 && loc < g_map_sz && loc < (int)env->map.size() && env->map[loc] == 0;
    };
    for (int loc = 0; loc < g_map_sz; loc++) {
        if (!free_at(loc)) continue;
        int r = loc / g_cols, c = loc % g_cols;
        bool e = c + 1 < g_cols && free_at(loc + 1);
        bool w = c > 0 && free_at(loc - 1);
        bool s = r + 1 < g_rows && free_at(loc + g_cols);
        bool n = r > 0 && free_at(loc - g_cols);
        int deg = (e ? 1 : 0) + (w ? 1 : 0) + (s ? 1 : 0) + (n ? 1 : 0);
        bool horizontal = e && w && !n && !s;
        bool vertical = n && s && !e && !w;
        if (deg <= 2 && (horizontal || vertical)) { g_is_door[loc] = 1; g_doors.push_back(loc); }
    }
    if (g_doors.empty() || (int)g_doors.size() > g_map_sz / 4) {
        g_doors.clear();
        g_is_door.clear();
        return;
    }

    g_door_delay.assign(g_map_sz, 0.0f);
    g_occ.assign(g_map_sz, 0);
    g_incoming.assign(g_map_sz, 0);
    g_claim.assign(g_map_sz, 0);
    g_occ_s = 0; g_in_s = 0; g_cl_s = 0;

    g_portal_ready = true;
    g_switch_on = (g_mode >= 2);
    g_switch_relaxed = (g_mode >= 3);
}

void portal_dispatch(SharedEnvironment* env) {
    if (!g_portal_ready) return;
    const int N = (int)env->system_states.size();
    if (N <= 0) return;
    if ((int)env->staged_actions.size() != N) return;

    g_occ_s++;
    g_in_s++;
    for (int i = 0; i < N; i++) {
        const State& s = env->system_states[i];
        int loc = s.location;
        if (loc >= 0 && loc < g_map_sz) g_occ[loc] = g_occ_s;
        if (s.counter.count > 0 && s.current_action == Action::FW) {
            int t = step_cell(loc, s.orientation);
            if (t >= 0) g_incoming[t] = g_in_s;
        }
    }

    for (size_t di = 0; di < g_doors.size(); di++) {
        int d = g_doors[di];
        auto it = g_dependency.find(d);
        bool front_delayed = false;
        if (it != g_dependency.end() && !it->second.empty()) {
            int a = it->second.front();
            if (a >= 0 && a < N && env->system_states[a].delay.inDelay) front_delayed = true;
        }
        g_door_delay[d] = g_door_delay[d] * g_delay_decay + (front_delayed ? 1.0f : 0.0f);
    }

    if (!g_switch_on) return;

    std::vector<int> order(g_doors.begin(), g_doors.end());
    std::sort(order.begin(), order.end(), [](int a, int b) { return g_door_delay[a] > g_door_delay[b]; });

    g_cl_s++;
    int switches = 0;
    for (size_t oi = 0; oi < order.size(); oi++) {
        if (switches >= g_max_pairs) break;
        int d = order[oi];
        auto it = g_dependency.find(d);
        if (it == g_dependency.end()) continue;
        std::list<int>& q = it->second;
        if (q.size() < 2) continue;
        int A = q.front();
        if (A < 0 || A >= N) continue;
        const State& sa = env->system_states[A];
        if (!(sa.delay.inDelay && sa.location != d)) continue;
        if (g_occ[d] == g_occ_s) continue;
        if (g_incoming[d] == g_in_s) continue;
        if (g_claim[d] == g_cl_s) continue;

        int chosen = -1, chosen_exit = -1;
        for (auto lit = std::next(q.begin()); lit != q.end(); ++lit) {
            int X = *lit;
            if (X < 0 || X >= N) continue;
            const State& sx = env->system_states[X];
            if (sx.delay.inDelay) continue;
            bool ok = true;
            if (sx.counter.count != 0) ok = false;
            int orix = sx.orientation;
            if (ok && (orix < 0 || orix > 3)) ok = false;
            int exitc = -1;
            if (ok && step_cell(sx.location, orix) != d) ok = false;
            if (ok && (env->staged_actions[X].empty() || env->staged_actions[X].front() != Action::FW)) ok = false;
            if (ok) {
                exitc = step_cell(d, orix);
                if (exitc < 0 || !cell_free(exitc)) ok = false;
            }
            if (ok && sa.location == exitc) ok = false;
            if (ok && !g_switch_pairs.count(enc3(d, A, X)) && !g_switch_relaxed) ok = false;
            if (ok && g_shadow_guard) {
                if (g_occ[exitc] == g_occ_s) ok = false;
                else if (g_claim[exitc] == g_cl_s) ok = false;
                else if (g_incoming[exitc] == g_in_s) ok = false;
            }
            if (ok) { chosen = X; chosen_exit = exitc; }
            break;
        }

        if (chosen >= 0) {
            for (auto lit = q.begin(); lit != q.end(); ++lit) {
                if (*lit == chosen) { q.erase(lit); q.push_front(chosen); break; }
            }
            g_claim[d] = g_cl_s;
            if (chosen_exit >= 0 && chosen_exit < g_map_sz) g_claim[chosen_exit] = g_cl_s;
            switches++;
        }
    }
}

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
    portal_setup(env);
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

    std::unordered_map<int, std::vector<std::pair<int, uint8_t>>> door_seq;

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
                if (g_switch_on && !g_is_door.empty()) {
                    int nl = cur[i].location;
                    int od = cur[i].orientation;
                    if (nl >= 0 && nl < g_map_sz && g_is_door[nl] && od >= 0 && od < 4)
                        door_seq[nl].push_back(std::make_pair(i, (uint8_t)od));
                }
            }
        }
    }

    for (int i = 0; i < N; i++) {
        if (action_index[i] < (int)staged_actions[i].size())
            staged_actions[i].resize(action_index[i]);
    }

    if (g_portal_ready && g_switch_on) {
        g_switch_pairs.clear();
        std::unordered_map<uint64_t, int> before_count;
        for (auto& kv : door_seq) {
            const std::vector<std::pair<int, uint8_t>>& seq = kv.second;
            for (size_t i = 0; i < seq.size(); i++)
                for (size_t j = i + 1; j < seq.size(); j++) {
                    int X = seq[i].first, Y = seq[j].first;
                    if (X == Y) continue;
                    before_count[enc2(X, Y, N)]++;
                }
        }
        std::vector<std::pair<double, uint64_t>> cands;
        for (auto& kv : door_seq) {
            int d = kv.first;
            const std::vector<std::pair<int, uint8_t>>& seq = kv.second;
            for (size_t i = 0; i < seq.size(); i++)
                for (size_t j = i + 1; j < seq.size(); j++) {
                    int X = seq[i].first, Y = seq[j].first;
                    if (X == Y) continue;
                    if (seq[i].second == seq[j].second) continue;
                    auto bc = before_count.find(enc2(X, Y, N));
                    if (bc != before_count.end() && bc->second >= 2) continue;
                    double ben = (1.0 + (double)g_door_delay[d]) * (double)(seq.size() - 1 - j) + 1.0;
                    cands.push_back(std::make_pair(ben, enc3(d, X, Y)));
                }
        }
        std::sort(cands.begin(), cands.end(),
                  [](const std::pair<double, uint64_t>& a, const std::pair<double, uint64_t>& b) { return a.first > b.first; });
        int lim = g_max_pairs;
        if ((int)cands.size() < lim) lim = (int)cands.size();
        for (int k = 0; k < lim; k++) g_switch_pairs.insert(cands[k].second);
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
    if (g_portal_ready) portal_dispatch(env);
    for (int i = 0; i < N; i++) decide(i, agent_command, env);
}

}
