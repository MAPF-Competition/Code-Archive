#pragma once
#include "Tasks.h"
#include "SharedEnv.h"
#include <unordered_set>
#include <unordered_map>
#include <vector>
#include <chrono>

// ---------------------------------------------------------------------------
// Task scheduler.
//   * mode 0  -> per-agent greedy (reference behaviour)
//   * mode 1  -> global smallest-cost-first greedy (one-shot, no reassignment)
//   * mode 2  -> rolling re-optimization: every reopt_period episodes the whole
//                set of not-yet-opened tasks (free OR assigned-but-not-opened)
//                is rematched against the movable agents, so early greedy
//                mistakes get corrected. Agents that already opened a task are
//                locked (competition rule). Hysteresis (reassign_gain) keeps an
//                agent on its current task unless a switch is clearly cheaper.
//   * cost(i,t) = w_make*makespan + w_first*h(loc_i, first_errand)
//                 + w_age*capped_age + w_nerr*num_errands
// ---------------------------------------------------------------------------
struct SchedParams
{
    int    mode    = 3;     // 0/1/2/3 (see above)
    double w_make  = 1.0;   // weight on full makespan
    double w_first = 1.14;  // weight on distance to the first errand
    double w_age   = -0.24; // weight on capped task age; <0 prefers older
    double w_nerr  = 19.2;  // weight on number of errands
    double age_cap = 323.0; // age saturates here, so the age term stays
                            // commensurate with distances at ANY horizon
    int    max_cand = 0;    // 0 = all free tasks; >0 cap candidates per agent

    // Global mode is O(agents*tasks); above this pair count fall back to the
    // incremental greedy so huge instances never starve the time budget.
    double gate_pairs = 1.419e7;

    // ---- mode 2 (rolling re-optimization) knobs --------------------------
    // stickiness bonus subtracted from the cost of an agent's CURRENT
    // not-yet-opened task, so it only switches when another task is cheaper by
    // more than this margin (0 = re-optimize freely, large = never switch).
    double reassign_gain = 0.0;
    // run the full re-optimization every N scheduling episodes; in between only
    // free agents are matched to free tasks (cheap). >=1.
    int    reopt_period  = 1;
    // bounded 2-opt improvement passes after the greedy match (0 = disabled).
    int    swap_rounds   = 0;

    // ---- congestion-aware cost (spreads robots -> less waiting) ----------
    // A coarse density map counts how many robots are already HEADING into
    // each cong_bin x cong_bin block (their current goals). Assigning a task
    // whose first errand sits in a crowded block costs w_cong * density, so
    // the matching prefers targets in emptier regions and the planner meets
    // less congestion. w_cong = 0 disables it (byte-for-byte legacy cost).
    double w_cong  = 0.0;   // weight on destination-density at the first errand
    int    cong_bin = 8;    // block size in cells for the density grid (>=1)

    // ---- mode 3: archive-inspired robust global scheduler -----------------
    // The 2024 public winner strongly weighted the first leg and repeatedly
    // rematched unopened tasks.  These controls expose that stronger
    // architecture without mutating protected task/environment state.
    double win_first       = 5.0;
    double win_chain       = 1.0;
    double win_turn        = 1.0;
    double win_density     = 1.0;
    double win_keep        = 20.0;
    double win_reassign    = 0.0;  // 0 is the async-safe v3.1 submission default
    int    win_reassign_safety = 50; // min distance from first errand to rematch
    double win_delay_ema   = 0.05;
    int    win_candidates  = 0;    // 0 = all tasks
    int    win_local_iters = 1000;
    int    win_threads     = 0;    // 0 = hardware_concurrency
    int    win_density_bin = 8;
};

class TaskScheduler
{
    public:
        SharedEnvironment* env;

        TaskScheduler(SharedEnvironment* env): env(env){};
        TaskScheduler(){env = new SharedEnvironment();};
        virtual ~TaskScheduler(){delete env;};
        virtual void initialize(int preprocess_time_limit);
        virtual void plan(int time_limit, std::vector<int> & proposed_schedule);

        SchedParams params;
        bool params_loaded = false;
        void load_params();

        // persistent free sets (kept across scheduling episodes, like the default)
        std::unordered_set<int> free_agents;
        std::unordered_set<int> free_tasks;

        // scheduling-episode counter (drives reopt_period in mode 2)
        long sched_episode = 0;

        // cost of assigning free task t to agent a (lower = better)
        double task_cost(int a, int t);

        // mode 2: rolling re-optimization over not-yet-opened tasks
        void plan_reopt(std::chrono::steady_clock::time_point endtime,
                        std::vector<int>& proposed_schedule);

        // mode 3: legal v3.1 port of the public winning scheduling ideas
        void plan_archive(std::chrono::steady_clock::time_point endtime,
                          std::vector<int>& proposed_schedule);
        double archive_cost(int agent, int task, bool keeping = false);
        double archive_eta(int agent, int task);
        void build_agent_density();
        void update_delay_estimate();

        // coarse destination-density grid (rebuilt each plan() when w_cong!=0)
        std::vector<int> dens_grid;
        int dens_bins_x = 0;
        void build_density();
        inline int bin_of(int loc) const
        {
            if (dens_grid.empty()) return 0;
            int b = params.cong_bin < 1 ? 1 : params.cong_bin;
            int r = loc / env->cols, c = loc % env->cols;
            return (r / b) * dens_bins_x + (c / b);
        }

        std::vector<int> agent_dens_grid;
        std::vector<int> agent_free_grid;
        int agent_bins_x = 0;
        double observed_delay = 0.0;
        std::unordered_map<int, int> archive_chain_cache;
        struct TaskTrace { int assigned_t = 0; double predicted = 0.0; int agent = -1; };
        std::unordered_map<int, TaskTrace> task_traces;
};
