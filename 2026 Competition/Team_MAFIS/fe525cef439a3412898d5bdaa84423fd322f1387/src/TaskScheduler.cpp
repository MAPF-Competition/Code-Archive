#include "TaskScheduler.h"
#include "SharedEnv.h"
#include "Tasks.h"
#include "nlohmann/json.hpp"

#include "scheduler.h"
#include "const.h"

#include "lorr_lib/Preprocess.h"
#include "lorr_lib/CostMatrix.h"
#include "lorr_lib/CandidatePruner.h"
#include "lorr_lib/Assignment.h"
#include "lorr_lib/LNSRepair.h"
#include "lorr_lib/SchedulerConfig.h"
#include "lorr_lib/OnlineDelayEstimator.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <unordered_map>
#include <unordered_set>

/**
 * Initializes the task scheduler with a given time limit for preprocessing.
 *
 * Loads lorr_lib per-map scheduler parameters, runs preprocessing (BFS h-tables,
 * traffic prior, bottleneck/region analysis), and builds the CandidatePruner
 * spatial index. Falls back to DefaultPlanner on failure.
 */
void TaskScheduler::initialize(int time_limit) {
    auto t0 = std::chrono::steady_clock::now();
    auto deadline = t0 + std::chrono::milliseconds(time_limit);

    try {
        // 1. Load per-map config.
        std::string config_path = "./config/scheduler_params.json";
        if (const char* env_var = std::getenv("LORR_SCHEDULER_CONFIG")) {
            config_path = env_var;
        }
        auto all_cfg = lorr::SchedulerConfig::load(config_path);
        params_ = all_cfg.for_map(env->map_name);

        // 2. Extract task endpoints from env->task_pool (may be sparse at init).
        std::vector<int> task_endpoints;
        task_endpoints.reserve(env->task_pool.size() * 2);
        for (const auto& kv : env->task_pool) {
            for (int cell : kv.second.locations) {
                task_endpoints.push_back(cell);
            }
        }

        // Build grid flat vector from env->map (row-major: 0 = free, 1 = obstacle)
        std::vector<int> grid(env->map.size());
        for (size_t i = 0; i < env->map.size(); ++i) {
            grid[i] = (env->map[i] == 0) ? 0 : 1;
        }

        // 3. Run Preprocess::run with remaining time budget.
        auto remain_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                             deadline - std::chrono::steady_clock::now())
                             .count();
        lorr::PreprocessConfig pp_cfg;
        // max_keys tiered by map size. Prior cap of 5000 caused Manhattan fallback
        // for most task endpoints on fulfill (70k cells) → -43% regression vs
        // default scheduler on fulfill-C (my 0.426 vs default 0.748 per
        // exec-track data cross-check). Default scheduler uses lazy BFS per
        // target on maps ≤90k cells (accurate distance); my fixed key-cell
        // approach needs to cover enough cells to match.
        //   ≤20k cells  (maze, room, random-64):  BFS from all free cells
        //   20k-90k     (bos, fulfill 70k):        up to 15000 keys (~GB RAM)
        //   >90k        (orz, iron):               5000 keys (server RAM limit)
        int n_cells = env->rows * env->cols;
        if (n_cells <= 20000) {
            pp_cfg.max_keys = n_cells;
        } else if (n_cells <= 90000) {
            pp_cfg.max_keys = 15000;
        } else {
            pp_cfg.max_keys = std::min(params_.k_prune * 500, 5000);
        }
        pp_cfg.traffic_walks = 2000;
        pp_cfg.walk_length = 100;
        pp_cfg.time_limit_ms = (int)std::max<long long>(1000, remain_ms * 2 / 3);
        pd_ = lorr::preprocess::run(grid, env->rows, env->cols, task_endpoints, pp_cfg);

        // 4. Build CandidatePruner from initial task_pool.
        pruner_ = std::make_unique<lorr::CandidatePruner>(env->rows, env->cols);
        for (const auto& kv : env->task_pool) {
            if (!kv.second.locations.empty()) {
                pruner_->add_task(kv.first, kv.second.locations[0]);
            }
        }

        // 5. OnlineDelayEstimator.
        delay_est_ = std::make_unique<lorr::OnlineDelayEstimator>(500, env->num_of_agents);
        delay_est_->set_num_agents(env->num_of_agents);

        prev_assignment_.assign(env->num_of_agents, -1);
        lorr_initialized_ = true;

        std::cerr << "[TaskScheduler] lorr init done: key_cells=" << pd_.key_cells.size()
                  << " bottlenecks=" << pd_.bottleneck_cells.size()
                  << " solver=" << params_.solver
                  << " k_prune=" << params_.k_prune << "\n";
    } catch (const std::exception& e) {
        std::cerr << "[TaskScheduler] lorr init failed: " << e.what()
                  << " -- falling back to DefaultPlanner::schedule_initialize\n";
        lorr_initialized_ = false;
    } catch (...) {
        std::cerr << "[TaskScheduler] lorr init failed (unknown) -- falling back\n";
        lorr_initialized_ = false;
    }

    if (!lorr_initialized_) {
        int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        if (limit < 0) limit = 0;
        DefaultPlanner::schedule_initialize(limit, env);
    }
}

/**
 * Plans a task schedule within a specified time limit.
 *
 * Core flow:
 *  1. Sync CandidatePruner with current open tasks
 *  2. Build agent snapshots
 *  3. Prune top-k candidates per free agent
 *  4. Build cost matrix
 *  5. Run assignment solver (greedy / hungarian / mincost_flow)
 *  6. LNS repair with remaining budget
 *  7. Validate + write to proposed_schedule
 */
void TaskScheduler::plan(int time_limit, std::vector<int>& proposed_schedule) {
    auto t0 = std::chrono::steady_clock::now();
    // Cap plan time to minimize race window with fast loop. Default planner
    // uses ~time_limit/2. We aim for MIN(time_limit/2, 200ms) — enough for LNS
    // but short enough that ongoing_tasks doesn't drift much during our run.
    int capped_limit = std::min(time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE, 200);
    if (capped_limit < 50) capped_limit = 50;
    auto deadline = t0 + std::chrono::milliseconds(capped_limit);

    proposed_schedule.assign(env->num_of_agents, -1);

    if (!lorr_initialized_) {
        // Fallback: delegate to default if we failed to init
        int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        if (limit < 0) limit = 0;
        DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
        return;
    }

    try {
        // 1. Sync pruner: rebuild on every cycle from current task_pool.
        // Strict filter: only tasks that are fully unassigned (agent_assigned == -1)
        // AND not opened (idx_next_loc == 0). Matches default scheduler's contract
        // and avoids schedule validation errors when fast loop concurrently mutates
        // ongoing_tasks during our plan() call.
        pruner_->clear();
        std::unordered_map<int, lorr::TaskRef> free_tasks;
        free_tasks.reserve(env->task_pool.size());
        for (const auto& kv : env->task_pool) {
            const Task& task = kv.second;
            if (task.idx_next_loc > 0) continue;        // already opened -> locked
            if (task.agent_assigned != -1) continue;    // already assigned to another agent
            if (task.locations.empty()) continue;
            lorr::TaskRef tr;
            tr.task_id = kv.first;
            tr.first_errand_cell = task.locations[0];
            tr.num_errands = (int)task.locations.size();
            tr.errand_cells = task.locations;
            free_tasks[kv.first] = tr;
            pruner_->add_task(kv.first, tr.first_errand_cell);
        }

        // 2. Build agent snapshot.
        // Carry over the current assignment for any agent that already has one.
        // The simulator races with the scheduler: between our snapshot and the
        // validation, tasks may have been opened by agents. To avoid scheduler
        // errors ("agent already opened task X"), we never reassign an agent
        // that currently has any task assigned — we only assign to agents with
        // curr_task_schedule[a] == -1. This matches the default scheduler's
        // contract and is always safe.
        std::vector<int> agent_current_task(env->num_of_agents, -1);
        std::vector<int> agent_assigned_count(env->num_of_agents, 0);

        // env->curr_task_schedule is the simulator's canonical current assignment.
        // Trust it unconditionally: if TaskManager's internal current_assignment[i]
        // still says T with idx_next_loc>0, deviating from T triggers scheduler
        // error case "schedule agent to another task who is already opened". Even if
        // task_pool momentarily lacks T due to read-race, preserving T is correct —
        // validation will clear it as "already finished" (case 2) if truly gone,
        // which is a harmless self-heal next cycle.
        for (int i = 0; i < env->num_of_agents && i < (int)env->curr_task_schedule.size(); ++i) {
            int tid = env->curr_task_schedule[i];
            if (tid < 0) continue;
            agent_current_task[i] = tid;
            agent_assigned_count[i]++;
        }

        std::vector<lorr::AgentRef> agents;
        agents.reserve(env->num_of_agents);
        for (int i = 0; i < env->num_of_agents; ++i) {
            lorr::AgentRef a;
            a.agent_id = i;
            a.current_cell = env->curr_states[i].location;
            a.is_free = (agent_current_task[i] == -1);
            a.idle_ticks = 0;
            a.assigned_count = agent_assigned_count[i];
            agents.push_back(a);
        }

        // Pre-fill proposed_schedule with current (non-free) assignments.
        for (int i = 0; i < env->num_of_agents; ++i) {
            if (agent_current_task[i] != -1) {
                proposed_schedule[i] = agent_current_task[i];
            }
        }

        // 3. Prune candidates for each free agent.
        std::vector<lorr::TaskRef> task_list;
        task_list.reserve(free_tasks.size());
        for (auto& kv : free_tasks) task_list.push_back(kv.second);

        std::vector<std::vector<int>> candidates(agents.size());
        for (size_t i = 0; i < agents.size(); ++i) {
            if (!agents[i].is_free) continue;
            candidates[i] = pruner_->top_k(agents[i].current_cell, params_.k_prune);
        }

        // 4. CostMatrix.
        lorr::CostMatrix::Config cm_cfg;
        cm_cfg.w_len = params_.w_len;
        cm_cfg.w_delay = params_.w_delay;
        cm_cfg.w_cong = params_.w_cong;
        cm_cfg.w_idle = params_.w_idle;
        cm_cfg.w_balance = params_.w_balance;
        cm_cfg.p_delay_eff = delay_est_->p_delay_effective();
        cm_cfg.expected_delay_duration = params_.expected_delay_duration;
        lorr::CostMatrix cm(pd_, cm_cfg);

        // 5. Solver selection. Downgrade to greedy+LNS when agent count exceeds
        // solver's scale limit (MCF SSP is O(flow*V*E); 1800 agents with 54k
        // edges ≈ 5 trillion ops, timed out orz900d on server).
        std::unique_ptr<lorr::AssignmentSolver> solver;
        int n_agents = (int)agents.size();
        std::string eff_solver = params_.solver;
        if (eff_solver == "hungarian" && n_agents >= 500) eff_solver = "mincost_flow";
        if (eff_solver == "mincost_flow" && n_agents >= 1000) eff_solver = "greedy_lns";

        if (eff_solver == "hungarian") {
            solver = std::make_unique<lorr::HungarianSolver>();
        } else if (eff_solver == "mincost_flow") {
            solver = std::make_unique<lorr::MinCostFlowSolver>();
        } else {
            solver = std::make_unique<lorr::GreedySolver>();
        }

        // 6. Warm-start prep: drop stale entries from prev_assignment_.
        std::vector<int> warm = prev_assignment_;
        warm.resize(agents.size(), -1);
        std::unordered_set<int> warm_claimed;
        for (size_t i = 0; i < warm.size(); ++i) {
            if (warm[i] < 0) continue;
            if (!free_tasks.count(warm[i]) || !agents[i].is_free) {
                warm[i] = -1;
            } else {
                warm_claimed.insert(warm[i]);
            }
        }

        auto init_deadline = t0 + std::chrono::milliseconds(time_limit / 10);
        int init_budget_ms = (int)std::chrono::duration_cast<std::chrono::milliseconds>(
                                 init_deadline - std::chrono::steady_clock::now())
                                 .count();
        if (init_budget_ms < 50) init_budget_ms = 50;

        std::vector<int> assignment;
        try {
            assignment = solver->solve(agents, task_list, candidates, cm, init_budget_ms);
        } catch (...) {
            // Fallback to greedy on solver failure.
            lorr::GreedySolver g;
            assignment = g.solve(agents, task_list, candidates, cm, init_budget_ms);
        }

        // 7. LNS repair with remaining budget minus safety margin.
        auto lns_deadline = deadline - std::chrono::milliseconds(50);
        int lns_budget_ms = (int)std::chrono::duration_cast<std::chrono::milliseconds>(
                                lns_deadline - std::chrono::steady_clock::now())
                                .count();
        if (lns_budget_ms > 10) {
            lorr::LNSRepair::Config lns_cfg;
            lns_cfg.destroy_frac = params_.destroy_frac;
            lns_cfg.max_iterations = params_.max_lns_iters;
            lns_cfg.seed = (int)(std::chrono::steady_clock::now().time_since_epoch().count() & 0x7fffffff);
            lorr::LNSRepair lns(lns_cfg);
            try {
                assignment = lns.improve(assignment, agents, task_list, candidates, cm, lns_budget_ms);
            } catch (...) {
                // keep existing assignment on LNS failure
            }
        }

        // 8. Validate + write.
        // Seed claimed set with the current-task ids we pre-filled, so the solver
        // output cannot duplicate them.
        std::unordered_set<int> final_claimed;
        for (int i = 0; i < env->num_of_agents; ++i) {
            if (agent_current_task[i] != -1) final_claimed.insert(agent_current_task[i]);
        }
        for (size_t i = 0; i < assignment.size(); ++i) {
            int tid = assignment[i];
            if (tid < 0) continue;
            if (!free_tasks.count(tid)) { assignment[i] = -1; continue; }
            if (final_claimed.count(tid)) { assignment[i] = -1; continue; }
            final_claimed.insert(tid);
        }

        for (size_t i = 0; i < assignment.size() && (int)i < env->num_of_agents; ++i) {
            if (agent_current_task[i] != -1) continue;  // keep current-task id
            proposed_schedule[i] = assignment[i];
        }
        prev_assignment_ = assignment;

        // Final safety pass: dedupe across the full proposed_schedule.
        // If any task still appears twice (e.g. due to races in the above
        // construction), keep the first agent that sees it.
        {
            std::unordered_set<int> seen;
            for (int i = 0; i < env->num_of_agents; ++i) {
                int tid = proposed_schedule[i];
                if (tid < 0) continue;
                if (seen.count(tid)) {
                    proposed_schedule[i] = -1;
                } else {
                    seen.insert(tid);
                }
            }
        }

        // 9. Observe delay events for online estimator.
        // SharedEnv doesn't expose per-tick delay counts directly; keep at 0
        // so estimator decays toward config value (currently 0).
        delay_est_->observe_tick(0);
    } catch (const std::exception& e) {
        std::cerr << "[TaskScheduler] lorr plan failed: " << e.what()
                  << " -- falling back to DefaultPlanner::schedule_plan\n";
        proposed_schedule.assign(env->num_of_agents, -1);
        int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        if (limit < 0) limit = 0;
        DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
    } catch (...) {
        std::cerr << "[TaskScheduler] lorr plan failed (unknown) -- falling back\n";
        proposed_schedule.assign(env->num_of_agents, -1);
        int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        if (limit < 0) limit = 0;
        DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
    }
}
