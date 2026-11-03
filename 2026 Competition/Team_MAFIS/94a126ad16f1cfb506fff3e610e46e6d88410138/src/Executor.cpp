#include "Executor.h"

#include "default_executor.h"

#include "lorr_lib/AgentExecState.h"
#include "lorr_lib/ExecutorConfig.h"
#include "lorr_lib/GoStopPolicy.h"
#include "lorr_lib/OnlineDelayEstimator.h"
#include "lorr_lib/Preprocess.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <memory>

void Executor::initialize(int preprocess_time_limit)
{
    auto t0 = std::chrono::steady_clock::now();
    auto deadline = t0 + std::chrono::milliseconds(preprocess_time_limit);

    // Parallel preparation of lorr_lib state — preprocessing runs alongside
    // default init; not yet used in next_command override (requires
    // counter-aware predicted-state tracking to avoid false-positive drift
    // during multi-tick FW actions). Kept ready for v2 of executor override.
    try {
        std::string path = "./config/executor_params.json";
        if (const char* var = std::getenv("LORR_EXECUTOR_CONFIG")) path = var;
        auto all = lorr::ExecutorConfig::load(path);
        lorr_params_ = all.for_map(env->map_name);

        std::vector<int> grid(env->map.size());
        for (size_t i = 0; i < env->map.size(); ++i) grid[i] = (env->map[i] == 0) ? 0 : 1;

        auto remain_ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
        lorr::PreprocessConfig pp_cfg;
        pp_cfg.max_keys = 500;
        pp_cfg.traffic_walks = 500;
        pp_cfg.walk_length = 60;
        pp_cfg.time_limit_ms = (int)std::max<long long>(500, remain_ms / 2);
        lorr_pd_ = lorr::preprocess::run(grid, env->rows, env->cols, /*task_endpoints=*/{}, pp_cfg);

        lorr::GoStopPolicy::Config pc;
        pc.tau = lorr_params_.tau;
        pc.lookahead = lorr_params_.lookahead;
        pc.bottleneck_weight = lorr_params_.bottleneck_weight;
        pc.bottleneck_window = lorr_params_.bottleneck_window;
        pc.neighbor_delay_factor = lorr_params_.neighbor_delay_factor;
        lorr_agent_counter_ = env->max_counter > 0 ? env->max_counter : 3;
        pc.drift_threshold = std::max(1, (int)(lorr_agent_counter_ * lorr_params_.drift_threshold_multiplier));
        lorr_policy_ = std::make_unique<lorr::GoStopPolicy>(pc);

        lorr_delay_est_ = std::make_unique<lorr::OnlineDelayEstimator>(500, env->num_of_agents);

        lorr_exec_states_.assign(env->num_of_agents, lorr::AgentExecState{});
        for (int i = 0; i < env->num_of_agents && i < (int)env->curr_states.size(); ++i) {
            lorr_exec_states_[i].agent_id = i;
            int loc = env->curr_states[i].location;
            lorr_exec_states_[i].predicted_cell = loc;
            lorr_exec_states_[i].actual_cell = loc;
        }

        lorr_initialized_ = true;
        std::cerr << "[Executor] lorr init done: bottlenecks=" << lorr_pd_.bottleneck_cells.size()
                  << " tau=" << lorr_params_.tau << "\n";
    } catch (const std::exception& e) {
        std::cerr << "[Executor] lorr init failed: " << e.what() << "\n";
        lorr_initialized_ = false;
    }

    DefaultPlanner::execute_initialize(preprocess_time_limit, env);
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    return DefaultPlanner::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    DefaultPlanner::execute_next_command(exec_time_limit, agent_command, env);

    if (!lorr_initialized_) return;
    if (agent_command.size() != (size_t)env->num_of_agents) return;
    if (lorr_exec_states_.size() != (size_t)env->num_of_agents) return;

    try {
        // Feed OnlineDelayEstimator from FRAMEWORK ground truth (State.delay.inDelay),
        // not from our own drift inference. Avoids feedback loop that sank override v2.
        int agents_in_delay = 0;
        for (int i = 0; i < env->num_of_agents; ++i) {
            auto& s = lorr_exec_states_[i];
            const State& cs = env->curr_states[i];
            if (cs.delay.inDelay) agents_in_delay++;

            // Counter-aware drift tracking for diagnostics only (no override dependence)
            if (cs.counter.count == 0) {
                if (s.predicted_cell != cs.location) s.drift_ticks++;
                else s.drift_ticks = 0;
            }
            s.actual_cell = cs.location;
            s.actual_orientation = cs.orientation;
        }
        lorr_delay_est_->observe_tick(agents_in_delay);

        // Override v3: delay-driven. Uses framework's State.delay.inDelay as
        // ground-truth delay signal (no drift inference → no feedback loop).
        // When observed real-delay rate exceeds threshold, STOP any GO agent
        // whose target cell is a currently-delayed neighbor (avoid piling into
        // a delayed agent).
        float pdelay_obs = lorr_delay_est_->p_delay_observed();
        // Per-map threshold from ExecutorParams.override_threshold; env var
        // LORR_OVERRIDE_THRESHOLD overrides for sweeps (takes precedence).
        float override_threshold = lorr_params_.override_threshold;
        if (const char* v = std::getenv("LORR_OVERRIDE_THRESHOLD")) {
            override_threshold = (float)std::atof(v);
        }
        bool override_enabled = pdelay_obs > override_threshold;

        // Map: currently-delayed agents' cells (they occupy cells longer than normal)
        std::unordered_set<int> delayed_agent_cells;
        if (override_enabled) {
            for (int j = 0; j < env->num_of_agents; ++j) {
                if (env->curr_states[j].delay.inDelay) {
                    delayed_agent_cells.insert(env->curr_states[j].location);
                }
            }
        }

        // Pass 1: compute predicted target cell for every agent (cell they'd be in
        // after this tick if agent_command stays GO). Needed for v4 conflict scan.
        std::vector<int> target_cell(env->num_of_agents, -1);
        for (int i = 0; i < env->num_of_agents; ++i) {
            int cell = env->curr_states[i].location;
            Action a = (i < (int)env->staged_actions.size() && !env->staged_actions[i].empty())
                            ? env->staged_actions[i][0] : W;
            if (a == FW) {
                int ori = env->curr_states[i].orientation;
                int r = cell / env->cols, c = cell % env->cols;
                switch (ori) {
                    case 0: c++; break;
                    case 1: r++; break;
                    case 2: c--; break;
                    case 3: r--; break;
                }
                if (r >= 0 && r < env->rows && c >= 0 && c < env->cols) {
                    target_cell[i] = r * env->cols + c;
                } else {
                    target_cell[i] = cell;  // would stay if out-of-bounds
                }
            } else {
                target_cell[i] = cell;  // rotation/wait keeps position
            }
        }

        int overrides = 0;

        // Pass 2 — v4 conflict resolution. DISABLED BY DEFAULT (v4_enabled=false).
        // Server run 2026-04-19 on 171483f: total -0.050 vs bcb87cd. Driven by
        // fulfill-B -0.121 and fulfill-C -0.341 (warehouse agents stack tightly
        // in aisles; v4 STOPs compound into chain stall). Code retained for
        // future per-map enable on tight maps where swap conflicts dominate.
        //
        // Two classes of conflicts resolved by STOPping the higher-id agent:
        //  (a) same-target conflict: two GO agents heading into the same cell.
        //  (b) head-to-head swap: agent i → j's current AND j → i's current.
        // 1-hop max — never follows further chain.
        if (lorr_params_.v4_enabled && override_enabled) {
            // Build cell → lowest-id GO-agent targeting it.
            std::unordered_map<int, int> cell_to_agent;
            cell_to_agent.reserve(env->num_of_agents * 2);
            for (int i = 0; i < env->num_of_agents; ++i) {
                if (agent_command[i] != GO) continue;
                if (target_cell[i] < 0) continue;
                // Skip if agent staying in place (W/CR/CCR) — not a cell-claim
                if (target_cell[i] == env->curr_states[i].location) continue;
                auto it = cell_to_agent.find(target_cell[i]);
                if (it == cell_to_agent.end()) {
                    cell_to_agent[target_cell[i]] = i;
                } else {
                    // Same-target conflict: keep lower-id (deterministic tiebreak).
                    int winner = std::min(i, it->second);
                    int loser  = std::max(i, it->second);
                    agent_command[loser] = STOP;
                    cell_to_agent[target_cell[i]] = winner;
                    overrides++;
                }
            }

            // Head-to-head swap scan. For each GO agent A with target = B's
            // current cell, check if B's target = A's current cell. If so,
            // STOP the higher-id one. Uses reverse map curr → agent_id.
            std::unordered_map<int, int> curr_to_agent;
            curr_to_agent.reserve(env->num_of_agents * 2);
            for (int i = 0; i < env->num_of_agents; ++i) {
                curr_to_agent[env->curr_states[i].location] = i;
            }
            for (int i = 0; i < env->num_of_agents; ++i) {
                if (agent_command[i] != GO) continue;
                int ti = target_cell[i];
                if (ti < 0 || ti == env->curr_states[i].location) continue;
                auto it = curr_to_agent.find(ti);
                if (it == curr_to_agent.end()) continue;
                int j = it->second;
                if (j == i || agent_command[j] != GO) continue;
                int tj = target_cell[j];
                if (tj == env->curr_states[i].location) {
                    // Swap detected. STOP higher-id.
                    int loser = std::max(i, j);
                    agent_command[loser] = STOP;
                    overrides++;
                }
            }
        }

        // Pass 3 — v3 delay-driven STOP. Applies AFTER v4 (sequential): if v4
        // already STOPped this agent, this is a no-op. If agent still GO after
        // v4 and target is a currently-delayed bottleneck cell, STOP.
        for (int i = 0; i < env->num_of_agents; ++i) {
            if (!override_enabled) break;
            if (agent_command[i] != GO) continue;
            int t = target_cell[i];
            if (t < 0 || t == env->curr_states[i].location) continue;
            if (delayed_agent_cells.count(t) && lorr_pd_.bottleneck_set.count(t)) {
                agent_command[i] = STOP;
                overrides++;
            }
        }

        // Pass 4 — update predicted_cell tracking (diagnostics + drift signal).
        for (int i = 0; i < env->num_of_agents; ++i) {
            auto& s = lorr_exec_states_[i];
            if (agent_command[i] == GO && target_cell[i] >= 0) {
                s.predicted_cell = target_cell[i];
            } else {
                s.predicted_cell = env->curr_states[i].location;
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "[Executor::next_command] lorr update failed: " << e.what() << "\n";
    }
}
