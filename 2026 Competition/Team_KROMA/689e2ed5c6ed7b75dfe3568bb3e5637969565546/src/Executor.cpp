#include "Executor.h"
#include <iostream>
#include <string>
#include <unordered_map>
#include <list>
#include <sstream>

#include "executor.h"
#include "log_flags.h"

// [v3.1.0 upgrade] tpg is now owned by DefaultPlanner (default_executor.cpp).
namespace DefaultPlanner {
    extern std::unordered_map<int, std::list<int>> tpg;
}

// --- TPG Logging ---

static std::string tpg_format_queues(const std::unordered_map<int, std::list<int>>& tpg) {
    std::string s;
    for (const auto& kv : tpg) {
        if (kv.second.empty()) continue;
        if (!s.empty()) s += ' ';
        s += std::to_string(kv.first);
        s += ':';
        bool first = true;
        for (int aid : kv.second) {
            if (!first) s += ',';
            s += std::to_string(aid);
            first = false;
        }
    }
    return s;
}

// Emit typed debug event (ignored by dashboard — regex requires "[TPG] t=")
// then dashboard-compatible full snapshot.
// Lines are pre-built to avoid interleaving with planner thread stderr.
[[maybe_unused]] static void emit_tpg(const char* type, int tick,
                      const std::string& delta,
                      const std::unordered_map<int, std::list<int>>& tpg) {
    std::string buf = "[TPG:";
    buf += type;
    buf += "] t=";
    buf += std::to_string(tick);
    if (!delta.empty()) { buf += ' '; buf += delta; }
    buf += "\n[TPG] t=";
    buf += std::to_string(tick);
    buf += ' ';
    buf += tpg_format_queues(tpg);
    buf += '\n';
    std::cerr << buf << std::flush;
}

void Executor::initialize(int preprocess_time_limit)
{
    // window_size = (int)env->min_planner_communication_time / (env->action_time*env->max_counter) + 1; //calculate the window size based on the communication time limit and action execution time
    // previous_locations.resize(env->num_of_agents, -1);
    DefaultPlanner::execute_initialize(preprocess_time_limit, env);
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    bool is_init = (env->system_timestep == 0);
    predicted_states = DefaultPlanner::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);

    if (is_init && LogFlags::tpg()) {
        emit_tpg("INIT", 0, "", DefaultPlanner::tpg);
    }

    // Emit staged action event for dashboard visualization
    if (LogFlags::plan()) {
        const std::vector<std::vector<Action>>& plan = plan_struct.actions;
        std::string line = "[STAGED] t=";
        line += std::to_string(env->system_timestep);
        line += " ";
        for (int i = 0; i < (int)plan.size(); i++) {
            if (i > 0) line += ',';
            bool any = false;
            int tcount = plan.empty() ? 0 : (int)plan[0].size();
            for (int t = 0; t < tcount; t++) {
                if (plan[i][t] == Action::FW) { line += 'F'; any = true; }
                else if (plan[i][t] == Action::CR) { line += 'R'; any = true; }
                else if (plan[i][t] == Action::CCR) { line += 'C'; any = true; }
            }
            if (!any) line += '-';
        }
        std::cerr << line << std::endl;
    }

    // Authoritative queue snapshot — staged_actions *after* MCP-window truncation.
    // Read the function-parameter reference (not env->staged_actions): the latter is
    // only refreshed later by Simulator::sync_shared_env at CompetitionSystem.cpp:218,
    // so env->staged_actions still holds the PREVIOUS cycle's queue at this point.
    // The `staged_actions` parameter is the same reference Simulator passes and the
    // executor mutated via resize(action_index[i]) just now.
    if (LogFlags::plan()) {
        std::string qline = "[STAGED-Q] t=";
        qline += std::to_string(env->system_timestep);
        qline += " ";
        for (int i = 0; i < (int)staged_actions.size(); i++) {
            if (i > 0) qline += ',';
            const auto& q = staged_actions[i];
            if (q.empty()) { qline += '-'; continue; }
            for (Action a : q) {
                if      (a == Action::FW)  qline += 'F';
                else if (a == Action::CR)  qline += 'R';
                else if (a == Action::CCR) qline += 'C';
                else if (a == Action::W)   qline += 'W';
            }
        }
        std::cerr << qline << std::endl;
    }

    if (LogFlags::tpg()) emit_tpg("PUSH", env->system_timestep, "", DefaultPlanner::tpg);

    return predicted_states;
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    // Diagnostic: max staged_actions size across all agents.  This is gated by
    // LORR_LOG_PLAN and is intentionally stderr-only so evaluated output is unchanged.
    if (LogFlags::plan()) {
        int max_sa = 0, sum_sa = 0, over3 = 0;
        const int num_agents = env->num_of_agents;
        for (int i = 0; i < num_agents; i++) {
            const int size = (int)env->staged_actions[i].size();
            if (size > max_sa) max_sa = size;
            sum_sa += size;
            if (size > 3) over3++;
        }
        if (max_sa > 0) {
            std::cerr << "[STAGED-SIZE] t=" << env->system_timestep
                      << " max=" << max_sa
                      << " avg=" << (num_agents > 0 ? sum_sa / num_agents : 0)
                      << " over3=" << over3 << std::endl;
        }
    }

    DefaultPlanner::execute_next_command(exec_time_limit, agent_command, env);
    if (LogFlags::tpg()) emit_tpg("POP", env->system_timestep, "", DefaultPlanner::tpg);
}

bool Executor::mcp(int agent_id, vector<bool> & curr_decision, std::vector<ExecutionCommand> & agent_command)
{
    (void)curr_decision;
    return DefaultPlanner::mcp(agent_id, agent_command, env);
}
