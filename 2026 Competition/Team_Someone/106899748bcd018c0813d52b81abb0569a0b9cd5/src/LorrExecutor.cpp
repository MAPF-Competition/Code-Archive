#include "LorrExecutor.h"

#include "LorrPreprocess.h"
#include "default_executor.h"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <string>
#include <unordered_map>
#include <vector>

namespace LORR {
namespace {

std::string lower_copy(std::string s)
{
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c){ return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string exec_variant()
{
    const char* raw = std::getenv("LORR_EXEC_VARIANT");
    return raw ? lower_copy(std::string(raw)) : std::string("default");
}

bool exec_has(const char* token)
{
    return exec_variant().find(token) != std::string::npos;
}

bool use_gate()
{
    const std::string v = exec_variant();
    return v.find("gate") != std::string::npos || v.find("resource") != std::string::npos ||
           v.find("bottleneck") != std::string::npos;
}

bool use_direction_gate()
{
    return use_gate() && !exec_has("clearonly") && !exec_has("nodir");
}

bool use_exit_clearance()
{
    return use_gate() && !exec_has("noclear") && !exec_has("dironly");
}

struct GateMemory {
    int rows = 0;
    int cols = 0;
    int nloc = 0;
    int stamp = 1;
    std::vector<int> occ_agent;
    std::vector<int> occ_stamp;
    std::vector<int> last_dir; // indexed by resource id; -1 means unset.
};

GateMemory g_gate;

void ensure_gate_memory(const SharedEnvironment* env)
{
    if (env == nullptr)
        return;
    const int nloc = env->rows * env->cols;
    if (g_gate.rows != env->rows || g_gate.cols != env->cols || g_gate.nloc != nloc) {
        g_gate.rows = env->rows;
        g_gate.cols = env->cols;
        g_gate.nloc = nloc;
        g_gate.stamp = 1;
        g_gate.occ_agent.assign(std::max(0, nloc), -1);
        g_gate.occ_stamp.assign(std::max(0, nloc), 0);
        g_gate.last_dir.clear();
    }
    if (++g_gate.stamp == 0) {
        std::fill(g_gate.occ_stamp.begin(), g_gate.occ_stamp.end(), 0);
        g_gate.stamp = 1;
    }
}

void mark_occupancy(const SharedEnvironment* env)
{
    ensure_gate_memory(env);
    if (env == nullptr)
        return;
    for (int i = 0; i < env->num_of_agents; i++) {
        if (i >= static_cast<int>(env->system_states.size()))
            break;
        int loc = env->system_states[i].location;
        if (loc >= 0 && loc < g_gate.nloc) {
            g_gate.occ_stamp[loc] = g_gate.stamp;
            g_gate.occ_agent[loc] = i;
        }
    }
}

int occupied_by(int loc)
{
    if (loc < 0 || loc >= g_gate.nloc)
        return -1;
    return (g_gate.occ_stamp[loc] == g_gate.stamp) ? g_gate.occ_agent[loc] : -1;
}

int next_location_for_forward(const SharedEnvironment* env, const State& s)
{
    if (env == nullptr || s.location < 0 || s.orientation < 0 || s.orientation > 3)
        return -1;
    static const int dr[4] = {0, 1, 0, -1};
    static const int dc[4] = {1, 0, -1, 0};
    const int r = s.location / env->cols;
    const int c = s.location % env->cols;
    const int nr = r + dr[s.orientation];
    const int nc = c + dc[s.orientation];
    if (nr < 0 || nr >= env->rows || nc < 0 || nc >= env->cols)
        return -1;
    return nr * env->cols + nc;
}

int apply_dir(int orientation, Action action)
{
    if (action == Action::CR) return (orientation + 1) & 3;
    if (action == Action::CCR) return (orientation + 3) & 3;
    return orientation;
}

int projected_exit_cell(const SharedEnvironment* env, int agent, int entry_loc, int entry_dir)
{
    if (env == nullptr || agent < 0 || agent >= static_cast<int>(env->staged_actions.size()))
        return -1;
    int loc = entry_loc;
    int dir = entry_dir;
    const auto& acts = env->staged_actions[agent];
    // acts[0] is the FW into entry_loc. Scan a few subsequent spatial actions.
    const int scan_limit = std::min<int>(static_cast<int>(acts.size()), 6);
    for (int k = 1; k < scan_limit; k++) {
        Action a = acts[k];
        if (a == Action::CR || a == Action::CCR) {
            dir = apply_dir(dir, a);
        } else if (a == Action::FW) {
            State tmp(loc, -1, dir, env->max_counter);
            return next_location_for_forward(env, tmp);
        } else if (a == Action::W || a == Action::NA) {
            continue;
        } else {
            break;
        }
    }
    return -1;
}

bool is_starting_forward(const SharedEnvironment* env, int agent, const std::vector<ExecutionCommand>& cmds)
{
    if (env == nullptr || agent < 0 || agent >= env->num_of_agents)
        return false;
    if (agent >= static_cast<int>(cmds.size()) || cmds[agent] != ExecutionCommand::GO)
        return false;
    if (agent >= static_cast<int>(env->staged_actions.size()) || env->staged_actions[agent].empty())
        return false;
    if (env->staged_actions[agent].front() != Action::FW)
        return false;
    if (agent >= static_cast<int>(env->system_states.size()))
        return false;
    const State& s = env->system_states[agent];
    if (s.delay.inDelay)
        return false;
    // Do not interrupt an already-started action; delays/collision model will handle it.
    if (s.counter.count > 0 || s.current_action == Action::FW)
        return false;
    return true;
}

struct Candidate {
    int agent = -1;
    int resource = -1;
    int dir = -1;
    int next = -1;
    int exit = -1;
};

bool exit_is_clear(const Candidate& c,
                   const SharedEnvironment* env,
                   const std::vector<ExecutionCommand>& cmds)
{
    if (c.exit < 0)
        return true;
    const int occ = occupied_by(c.exit);
    if (occ < 0 || occ == c.agent)
        return true;
    if (occ >= static_cast<int>(env->system_states.size()))
        return false;

    // Conservative clearance: a robot at the projected exit is considered blocking unless it is
    // already well into a forward action. This avoids starting a corridor/door entry that has no
    // downstream storage under stochastic pauses.
    const State& os = env->system_states[occ];
    if (os.delay.inDelay)
        return false;
    if (occ < static_cast<int>(cmds.size()) && cmds[occ] == ExecutionCommand::GO &&
        occ < static_cast<int>(env->staged_actions.size()) && !env->staged_actions[occ].empty() &&
        env->staged_actions[occ].front() == Action::FW && os.counter.count > 0) {
        return true;
    }
    return false;
}

void apply_bottleneck_gate(std::vector<ExecutionCommand>& cmds, SharedEnvironment* env)
{
    if (!use_gate() || env == nullptr || !preprocessing_ready())
        return;
    const MapKind kind = map_kind();
    if (kind == MapKind::Warehouse || kind == MapKind::Iron)
        return; // generic gate is intentionally disabled for these maps.

    mark_occupancy(env);

    std::vector<Candidate> candidates;
    candidates.reserve(std::min(1024, env->num_of_agents));
    int max_resource = -1;
    for (int i = 0; i < env->num_of_agents; i++) {
        if (!is_starting_forward(env, i, cmds))
            continue;
        const State& s = env->system_states[i];
        const int next = next_location_for_forward(env, s);
        if (next < 0)
            continue;
        const int res = map_resource(next);
        if (res < 0)
            continue;

        const int rsize = map_resource_size(res);
        if (exec_has("small") && rsize > 8)
            continue;
        if (exec_has("tiny") && rsize > 3)
            continue;

        Candidate c;
        c.agent = i;
        c.resource = res;
        c.dir = s.orientation;
        c.next = next;
        c.exit = projected_exit_cell(env, i, next, s.orientation);
        candidates.push_back(c);
        if (res > max_resource) max_resource = res;
    }

    if (candidates.empty())
        return;

    if (max_resource >= static_cast<int>(g_gate.last_dir.size()))
        g_gate.last_dir.resize(max_resource + 1, -1);

    std::vector<std::array<int, 4>> dir_count(max_resource + 1);
    for (auto& a : dir_count) a = {0, 0, 0, 0};
    for (const Candidate& c : candidates) {
        if (c.dir >= 0 && c.dir < 4)
            dir_count[c.resource][c.dir]++;
    }

    std::vector<int> chosen_dir(max_resource + 1, -1);
    for (int r = 0; r <= max_resource; r++) {
        int total = 0;
        for (int d = 0; d < 4; d++) total += dir_count[r][d];
        if (total == 0)
            continue;
        int chosen = -1;
        int best = -1;
        const int prev = (r < static_cast<int>(g_gate.last_dir.size())) ? g_gate.last_dir[r] : -1;
        if (prev >= 0 && prev < 4 && dir_count[r][prev] > 0) {
            chosen = prev;
            best = dir_count[r][prev];
        }
        for (int d = 0; d < 4; d++) {
            if (dir_count[r][d] > best) {
                best = dir_count[r][d];
                chosen = d;
            }
        }
        chosen_dir[r] = chosen;
    }

    for (const Candidate& c : candidates) {
        bool allow = true;
        if (use_direction_gate() && c.resource >= 0 && c.resource < static_cast<int>(chosen_dir.size())) {
            int total_dirs = 0;
            for (int d = 0; d < 4; d++) if (dir_count[c.resource][d] > 0) total_dirs++;
            if (total_dirs > 1 && chosen_dir[c.resource] >= 0 && c.dir != chosen_dir[c.resource])
                allow = false;
        }
        if (allow && use_exit_clearance() && !exit_is_clear(c, env, cmds))
            allow = false;
        if (!allow)
            cmds[c.agent] = ExecutionCommand::STOP;
    }

    for (int r = 0; r <= max_resource; r++) {
        if (chosen_dir[r] >= 0)
            g_gate.last_dir[r] = chosen_dir[r];
    }
}

} // namespace

void executor_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    if (use_gate()) {
        // Idempotent if scheduler/planner already initialized preprocessing.
        initialize_preprocessing(env, std::max(1, preprocess_time_limit / 4));
    }
    DefaultPlanner::execute_initialize(preprocess_time_limit, env);
}

std::vector<State> executor_process_new_plan(int sync_time_limit,
                                             Plan& plan,
                                             std::vector<std::vector<Action>>& staged_actions,
                                             SharedEnvironment* env)
{
    return DefaultPlanner::execute_process_new_plan(sync_time_limit, plan, staged_actions, env);
}

void executor_next_command(int exec_time_limit,
                           std::vector<ExecutionCommand>& agent_command,
                           SharedEnvironment* env)
{
    DefaultPlanner::execute_next_command(exec_time_limit, agent_command, env);
    apply_bottleneck_gate(agent_command, env);
}

} // namespace LORR
