#include "Entry.h"
#include "Tasks.h"
#include "utils.h"
#include "heuristics.h"
#include "LandmarkOracle.h"
#include "CorridorRegistry.h"
#include "SchedulerETA.h"
#include <chrono>
#include <iostream>
#include <string>

using SteadyClock = std::chrono::steady_clock;
using Ms = std::chrono::milliseconds;

// Global landmark oracle — built during preprocessing, used by TaskScheduler.
LandmarkOracle g_landmark_oracle;

// ========== S1: Task Completion Telemetry ==========
struct AgentTaskSnapshot {
    int last_task_id = -1;
    int t_proposed = -1;
    int t_effective = -1;
    int assignment_distance = -1;   // manhattan
    int landmark_distance = -1;     // landmark oracle (better estimate)
    int pickup_loc = -1;
    int delivery_loc = -1;
    int num_errands = 0;
    int agent_zone = -1;
    int pickup_zone = -1;
    float eta_at_assignment = -1.0f;
    int optimistic_ticks = -1;
};

// Per-completed-task record (for cohort analysis + ETA learning)
struct CompletedTaskRecord {
    int close_time;
    int assignment_distance;    // manhattan
    int landmark_distance;      // landmark oracle
    int agent_zone;
    int pickup_zone;
    float eta_at_assignment;
    int optimistic_ticks;
    int num_errands;
    int pickup_delivery_dist;
};

static std::vector<AgentTaskSnapshot> s_agent_snapshot;
static int s_total_completed = 0;
SchedulerETA g_scheduler_eta;        // global — accessed by TaskScheduler
bool g_scheduler_eta_initialized = false;

// Rolling window for periodic stats
static std::vector<CompletedTaskRecord> s_completed_window;

void Entry::initialize(int preprocess_time_limit)
{
    auto t0 = SteadyClock::now();

    // Build landmark oracle during preprocessing.
    // The 30-min preprocessing budget is the key untapped resource.
    int map_area = env->rows * env->cols;
    int target_landmarks = 0;
    int oracle_budget_ms = 0;

    if (map_area > 100000) {
        // brc202d-class (481x530=255K): large sparse, benefits most.
        target_landmarks = 400;
        oracle_budget_ms = std::min(preprocess_time_limit * 4 / 5, 600000);
    } else if (map_area > 10000) {
        // paris/warehouse/sortation-class.
        target_landmarks = 250;
        oracle_budget_ms = std::min(preprocess_time_limit * 3 / 5, 300000);
    } else {
        // Small maps: BFS is already fast inline, but still helpful.
        target_landmarks = 50;
        oracle_budget_ms = std::min(preprocess_time_limit / 4, 60000);
    }

    g_landmark_oracle.build(env->map, env->rows, env->cols,
                            target_landmarks, oracle_budget_ms);

    auto t_oracle = SteadyClock::now();
    std::cerr << "[Entry::initialize] oracle done in "
              << std::chrono::duration_cast<Ms>(t_oracle - t0).count() << "ms"
              << " landmarks=" << g_landmark_oracle.num_landmarks()
              << std::endl;

    // Build corridor registry for head-on metrics
    g_corridor_registry.build(env->map, env->rows, env->cols);
    std::string map_hint = env->map_name;
    if (map_hint.find("warehouse") != std::string::npos ||
        map_hint.find("sortation") != std::string::npos) {
        g_corridor_registry.activate();
    }

    scheduler->initialize(preprocess_time_limit);
    auto t1 = SteadyClock::now();
    std::cerr << "[Entry::initialize] scheduler done in "
              << std::chrono::duration_cast<Ms>(t1 - t_oracle).count() << "ms"
              << std::endl;

    planner->initialize(preprocess_time_limit);
    auto t2 = SteadyClock::now();
    std::cerr << "[Entry::initialize] planner done in "
              << std::chrono::duration_cast<Ms>(t2 - t1).count() << "ms"
              << " total=" << std::chrono::duration_cast<Ms>(t2 - t0).count() << "ms"
              << std::endl;
}

void Entry::compute(int time_limit, Plan & plan, std::vector<int> & proposed_schedule)
{
    int na = env->num_of_agents;
    int ts = env->system_timestep;

    // === S1: Init snapshot on first call ===
    if (static_cast<int>(s_agent_snapshot.size()) != na) {
        s_agent_snapshot.assign(na, AgentTaskSnapshot{});
    }

    // === S1: Detect completions from new_freeagents ===
    for (int agent_id : env->new_freeagents) {
        if (agent_id >= 0 && agent_id < na) {
            auto& snap = s_agent_snapshot[agent_id];
            if (snap.last_task_id >= 0 && snap.t_effective >= 0) {
                int close_time = ts - snap.t_effective;
                int pd_dist = 0;
                if (snap.num_errands > 1 && snap.pickup_loc >= 0 && snap.delivery_loc >= 0) {
                    int cols = env->cols;
                    pd_dist = std::abs(snap.pickup_loc / cols - snap.delivery_loc / cols)
                            + std::abs(snap.pickup_loc % cols - snap.delivery_loc % cols);
                }
                s_completed_window.push_back({close_time, snap.assignment_distance,
                    snap.landmark_distance,
                    snap.agent_zone, snap.pickup_zone,
                    snap.eta_at_assignment, snap.optimistic_ticks,
                    snap.num_errands, pd_dist});
                s_total_completed++;

                // Update ETA model from completed task
                if (g_scheduler_eta_initialized && snap.optimistic_ticks > 0) {
                    g_scheduler_eta.update(snap.agent_zone, snap.pickup_zone,
                                       close_time, snap.optimistic_ticks);
                }
            }
            snap = AgentTaskSnapshot{};  // reset all fields
        }
    }

    auto t0 = SteadyClock::now();

    scheduler->plan(time_limit,proposed_schedule);
    auto t1 = SteadyClock::now();

    // === S1/S2: Detect new assignments + compute ETA ===
    // comm_ticks: approximate ticks between proposal and execution
    int comm_ticks = 40;  // fallback: 4 steps × 10 ticks
    if (env->curr_timestep > env->system_timestep) {
        comm_ticks = env->curr_timestep - env->system_timestep;
    }

    // Init ETA model using WarehouseOpt zones (from scheduler)
    if (!g_scheduler_eta_initialized && scheduler->warehouse_opt.is_warehouse) {
        int nz = scheduler->warehouse_opt.num_zones;
        if (nz > 0) {
            g_scheduler_eta.init(nz);
            g_scheduler_eta_initialized = true;
            std::cerr << "[ETAModel] initialized with " << nz
                      << " WarehouseOpt zones" << std::endl;
        }
    }
    if (!g_scheduler_eta_initialized) {
        // Fallback for non-warehouse maps
        int nz = std::max(1, std::min(200,
            static_cast<int>(std::sqrt(env->rows * env->cols / 100))));
        g_scheduler_eta.init(nz);
        g_scheduler_eta_initialized = true;
    }

    for (int i = 0; i < na; i++) {
        int new_task = proposed_schedule[i];
        auto& snap = s_agent_snapshot[i];
        if (new_task != snap.last_task_id) {
            snap = AgentTaskSnapshot{};  // reset all fields
            snap.last_task_id = new_task;
            snap.t_proposed = ts;
            snap.t_effective = ts + comm_ticks;
            if (new_task >= 0) {
                auto it = env->task_pool.find(new_task);
                if (it != env->task_pool.end() && !it->second.locations.empty()) {
                    const auto& locs = it->second.locations;
                    int pickup = locs[it->second.idx_next_loc];
                    int agent_loc = env->curr_states[i].location;
                    int cols = env->cols;

                    // Manhattan distance
                    int manh = std::abs(agent_loc / cols - pickup / cols)
                             + std::abs(agent_loc % cols - pickup % cols);
                    snap.assignment_distance = manh;
                    snap.pickup_loc = pickup;
                    snap.delivery_loc = (locs.size() > 1) ? locs.back() : pickup;
                    snap.num_errands = static_cast<int>(locs.size());

                    // Optimistic ticks (distance × 10)
                    int map_dist = manh;
                    if (g_landmark_oracle.is_ready()) {
                        int lb = g_landmark_oracle.lower_bound(agent_loc, pickup);
                        if (lb > 0) map_dist = lb;
                    }
                    snap.optimistic_ticks = map_dist * 10;
                    snap.landmark_distance = map_dist;

                    // Zone from WarehouseOpt (same zones scheduler uses)
                    const auto& cz = scheduler->warehouse_opt.cell_zone;
                    if (!cz.empty() && agent_loc < static_cast<int>(cz.size())
                        && pickup < static_cast<int>(cz.size())) {
                        snap.agent_zone = std::max(0, cz[agent_loc]);
                        snap.pickup_zone = std::max(0, cz[pickup]);
                    } else {
                        // Fallback for non-warehouse: simple grid zone
                        int nz = g_scheduler_eta.num_zones;
                        int zr = std::max(1, static_cast<int>(std::sqrt(nz)));
                        int zc = std::max(1, nz / zr);
                        snap.agent_zone = std::min(
                            (agent_loc / cols * zr / env->rows) * zc
                            + (agent_loc % cols * zc / cols), nz - 1);
                        snap.pickup_zone = std::min(
                            (pickup / cols * zr / env->rows) * zc
                            + (pickup % cols * zc / cols), nz - 1);
                    }

                    // ETA estimate
                    snap.eta_at_assignment = g_scheduler_eta.estimate(
                        snap.agent_zone, snap.pickup_zone, snap.optimistic_ticks);
                }
            }
        }
    }

    update_goal_locations(proposed_schedule);
    auto t2 = SteadyClock::now();

    planner->plan(time_limit,plan);
    auto t3 = SteadyClock::now();

    auto sched_ms = std::chrono::duration_cast<Ms>(t1 - t0).count();
    auto goals_ms = std::chrono::duration_cast<Ms>(t2 - t1).count();
    auto plan_ms  = std::chrono::duration_cast<Ms>(t3 - t2).count();
    auto total_ms = std::chrono::duration_cast<Ms>(t3 - t0).count();

    // Log every ~5 planning cycles
    static int s_compute_count = 0;
    s_compute_count++;
    if (s_compute_count % 5 == 0)
    {
        int assigned = 0;
        for (size_t i = 0; i < proposed_schedule.size(); i++)
            if (proposed_schedule[i] != -1) assigned++;

        std::cerr << "[Entry::compute] sys_ts=" << env->system_timestep
                  << " time_limit=" << time_limit
                  << " sched=" << sched_ms << "ms"
                  << " goals=" << goals_ms << "ms"
                  << " plan=" << plan_ms << "ms"
                  << " total=" << total_ms << "ms"
                  << " assigned=" << assigned << "/" << proposed_schedule.size()
                  << std::endl;

        // === S1: Task completion telemetry (completed cohort) ===
        if (!s_completed_window.empty()) {
            int n = static_cast<int>(s_completed_window.size());

            // Close time stats
            std::vector<int> close_times;
            for (const auto& r : s_completed_window) close_times.push_back(r.close_time);
            std::sort(close_times.begin(), close_times.end());
            int sum_ct = 0;
            for (int ct : close_times) sum_ct += ct;
            int avg_ct = sum_ct / n;
            int p90_ct = close_times[std::min(n-1, n * 9 / 10)];
            int mx_ct = close_times.back();
            int long_count = 0;
            for (int ct : close_times) { if (ct > 200) long_count++; }

            // Assignment distance stats (from completed cohort, not snapshot)
            int sum_dist = 0, dist_count = 0;
            for (const auto& r : s_completed_window) {
                if (r.assignment_distance >= 0) {
                    sum_dist += r.assignment_distance;
                    dist_count++;
                }
            }
            int avg_dist = (dist_count > 0) ? sum_dist / dist_count : 0;

            // Assigned agents (agents with a task, not "pending tasks")
            int assigned_agents = 0;
            for (int i = 0; i < na; i++) {
                if (s_agent_snapshot[i].last_task_id >= 0) assigned_agents++;
            }

            // New tasks revealed this window
            int new_revealed = static_cast<int>(env->new_tasks.size());

            // Pickup-delivery distance (multi-errand tasks only)
            int sum_pd = 0, pd_count = 0;
            for (const auto& r : s_completed_window) {
                if (r.num_errands > 1 && r.pickup_delivery_dist > 0) {
                    sum_pd += r.pickup_delivery_dist;
                    pd_count++;
                }
            }

            // Bin close_time by assign_dist buckets
            int short_dist_ct = 0, short_dist_n = 0;  // assign_dist <= 10
            int long_dist_ct = 0, long_dist_n = 0;    // assign_dist > 20
            for (const auto& r : s_completed_window) {
                if (r.assignment_distance >= 0 && r.assignment_distance <= 10) {
                    short_dist_ct += r.close_time;
                    short_dist_n++;
                } else if (r.assignment_distance > 20) {
                    long_dist_ct += r.close_time;
                    long_dist_n++;
                }
            }

            std::cerr << "[TaskTelemetry] ts=" << env->system_timestep
                      << " completed=" << n
                      << " avg_close=" << avg_ct
                      << " p90_close=" << p90_ct
                      << " max_close=" << mx_ct
                      << " long(>200t)=" << long_count
                      << " avg_assign_dist=" << avg_dist
                      << (pd_count > 0 ? " avg_pd_dist=" + std::to_string(sum_pd / pd_count) : "")
                      << " total_completed=" << s_total_completed
                      << " assigned_agents=" << assigned_agents
                      << std::endl;

            // S2: close_time by assign_dist bucket
            std::cerr << "[S2_CostBreak] ts=" << env->system_timestep
                      << " short_dist(<=10): n=" << short_dist_n
                      << " avg_close=" << (short_dist_n > 0 ? short_dist_ct / short_dist_n : 0)
                      << " long_dist(>20): n=" << long_dist_n
                      << " avg_close=" << (long_dist_n > 0 ? long_dist_ct / long_dist_n : 0)
                      << std::endl;

            // Planner-aware signal: landmark_distance vs close_time
            int short_lm_ct = 0, short_lm_n = 0;  // landmark_dist <= 10
            int long_lm_ct = 0, long_lm_n = 0;    // landmark_dist > 20
            for (const auto& r : s_completed_window) {
                if (r.landmark_distance >= 0 && r.landmark_distance <= 10) {
                    short_lm_ct += r.close_time; short_lm_n++;
                } else if (r.landmark_distance > 20) {
                    long_lm_ct += r.close_time; long_lm_n++;
                }
            }
            // Compute rank correlation: how many pairs have (lm_a < lm_b) ↔ (close_a < close_b)
            int concordant = 0, discordant = 0;
            int n_cw = static_cast<int>(s_completed_window.size());
            for (int ii = 0; ii < std::min(n_cw, 20); ii++) {
                for (int jj = ii + 1; jj < std::min(n_cw, 20); jj++) {
                    const auto& a = s_completed_window[ii];
                    const auto& b = s_completed_window[jj];
                    if (a.landmark_distance < 0 || b.landmark_distance < 0) continue;
                    bool lm_order = (a.landmark_distance < b.landmark_distance);
                    bool ct_order = (a.close_time < b.close_time);
                    if (lm_order == ct_order) concordant++;
                    else discordant++;
                }
            }
            int rank_total = concordant + discordant;
            float rank_corr = (rank_total > 0)
                ? static_cast<float>(concordant - discordant) / rank_total : 0.0f;

            std::cerr << "[PlannerSignal] ts=" << env->system_timestep
                      << " short_lm(<=10): n=" << short_lm_n
                      << " avg_close=" << (short_lm_n > 0 ? short_lm_ct/short_lm_n : 0)
                      << " long_lm(>20): n=" << long_lm_n
                      << " avg_close=" << (long_lm_n > 0 ? long_lm_ct/long_lm_n : 0)
                      << " rank_corr=" << rank_corr
                      << " (concordant=" << concordant << " discordant=" << discordant << ")"
                      << std::endl;

            // ETA model prediction error
            float sum_err = 0; int err_count = 0;
            for (const auto& r : s_completed_window) {
                if (r.eta_at_assignment > 0 && r.close_time > 0) {
                    sum_err += std::fabs(r.eta_at_assignment - static_cast<float>(r.close_time));
                    err_count++;
                }
            }
            // ETA ranking quality: short_eta vs long_eta close times
            float median_eta = 0;
            if (err_count > 0) {
                std::vector<float> etas;
                for (const auto& r : s_completed_window) {
                    if (r.eta_at_assignment > 0) etas.push_back(r.eta_at_assignment);
                }
                if (!etas.empty()) {
                    std::sort(etas.begin(), etas.end());
                    median_eta = etas[etas.size() / 2];
                }
            }
            int short_eta_close = 0, short_eta_n = 0;
            int long_eta_close = 0, long_eta_n = 0;
            if (median_eta > 0) {
                for (const auto& r : s_completed_window) {
                    if (r.eta_at_assignment > 0 && r.eta_at_assignment <= median_eta) {
                        short_eta_close += r.close_time; short_eta_n++;
                    } else if (r.eta_at_assignment > median_eta) {
                        long_eta_close += r.close_time; long_eta_n++;
                    }
                }
            }

            if (err_count > 0 || g_scheduler_eta_initialized) {
                std::cerr << "[ETAModel] ts=" << env->system_timestep
                          << " global_delay=" << g_scheduler_eta.global_delay
                          << " samples=" << g_scheduler_eta.global_samples
                          << " pred_error=" << (err_count > 0 ? static_cast<int>(sum_err / err_count) : -1)
                          << " short_eta_close=" << (short_eta_n > 0 ? short_eta_close/short_eta_n : -1)
                          << " long_eta_close=" << (long_eta_n > 0 ? long_eta_close/long_eta_n : -1)
                          << std::endl;
            }
        }
        s_completed_window.clear();
    }
}

// Set the next goal locations for each agent based on the proposed schedule
void Entry::update_goal_locations(std::vector<int> & proposed_schedule)
{
    // record the proposed schedule so that we can tell the planner
    env->curr_task_schedule = proposed_schedule;

    // The first unfinished errand/location of each task is the next goal for the assigned agent.
    for (size_t i = 0; i < proposed_schedule.size(); i++)
    {
        env->goal_locations[i].clear();
        int t_id = proposed_schedule[i];
        if (t_id == -1)
            continue;

        auto& task = env->task_pool[t_id];
        env->goal_locations[i].push_back({task.locations[task.idx_next_loc], task.t_revealed});
    }
    return;
}