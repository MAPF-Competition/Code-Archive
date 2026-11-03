// Hybrid task scheduler with preprocessing distance cache.
//
// Preprocessing (30-min budget):
//   1. Classify map structure (agent density → scheduler strategy)
//   2. Pre-compute BFS distance tables via get_h() for O(1) runtime lookup
//
// Runtime:
//   - High agent density maps (fulfill/warehouse): delegate to default scheduler
//     (default's greedy full-scan performs better on structured corridors)
//   - Low agent density maps (random/city/game): batch assignment with
//     short-task priority using pre-computed distances

#include "TaskScheduler.h"
// Atlas controller bridge (owner wiring). LORR_CONTROLLER=atlas selects the Atlas
// arm; unset/anything-else keeps the dp_fork arm untouched. Included after
// TaskScheduler.h so the framework value types are already visible to the bridge.
#include "integration/framework_bridge_entry.h"
#include "ProfTimer.h"
#include "scheduler.h"
#include "heuristics.h"
#include "const.h"
#include "SolverStats.h"
#include "reassignment.h"
#include "scheduler_policy.h"
#include "dp_fork/congestion.h"
#include "dp_fork/door_detour.h"
#include "dp_fork/traffic_signal.h"
#include "dp_fork/cap_queue.h"
#include "dp_fork/idle_dwell.h"
#include "dp_fork/room_zones.h"
#include "dp_fork/delay_state.h"
#include "dp_fork/dist_oracle.h"
#include "dp_fork/dyn_cap.h"
#include "dp_fork/goal_bfs_prefetch.h"
#include "dp_fork/map_config.h"
#include "dp_fork/epibt_core.h"
#include "dp_fork/epibt_race.h"
#include "dp_fork/fw_realloc.h"
#include "dp_fork/rescue_valve.h"
#include "dp_fork/guide_transfer.h"
#include "dp_fork/hier_decomp.h"
#include "dp_fork/junction_reservation.h"
#include "dp_fork/lane_field.h"
#include "dp_fork/local_phi.h"
#include "dp_fork/pibt_regret.h"
#include "dp_fork/occupancy_field.h"
#include "dp_fork/orient_h.h"
#include "dp_fork/op_gen_dump.h"
#include "dp_fork/parallel_guide.h"
#include "dp_fork/flow.h"
#include "dp_fork/restart_racing.h"
#include "dp_fork/race_accept_log.h"
#include "dp_fork/race_writeback.h"
#include "dp_fork/anneal_exec.h"
#include "dp_fork/a0_oracle_probe.h"
#include "dp_fork/executor_stage_runtime.h"
#include "dp_fork/dyn_fleet.h"
#include "dp_fork/refine.h"
#include "dp_fork/lns_gate.h"
#include "dp_fork/global_assign.h"
#include "dp_fork/sched_orient.h"
#include "dp_fork/sched_extras.h"
#include "dp_fork/gpu_dist.h"
#include "dp_fork/guide_budget.h"
#include "dp_fork/btpg_switch.h"
#include "dp_fork/winner_gate.h"
#include "dp_fork/static_guidance.h"
#include "dp_fork/turn_penalty.h"
#include "dp_fork/alt_subset.h"
#include "dp_fork/guide_admission.h"
#include "dp_fork/h0_probe.h"
#include "dp_fork/flow_sum.h"
#include "dp_fork/route_eff.h"
#include "dp_fork/errand_lookthrough.h"
#include "dp_fork/preopen_rematch.h"
#include "dp_fork/preopen_rematch_gate.h"
#include "dp_fork/chain_tail_probe.h"
#include "dp_fork/sched_recall_probe.h"
#include "dp_fork/preopen_eligibility.h"
#include "dp_fork/preopen_batch.h"
#include "dp_fork/preopen_batch_gate.h"
#include "dp_fork/preopen_batch_eligibility.h"
#include "dp_fork/default_scan_replica.h"
#include "dp_fork/sched_cold_probe.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "../rovnou/static/map_profiles.h"
#include "../rovnou/static/ship_pin.h"

namespace {

constexpr int TOP_K = 16;

bool g_use_default_scheduler = false;
bool g_precomputed = false;
bool g_corridor_custom_probe_active = false;
constexpr int kEarlyFinishMinReserveTtl = 2;

int manhattan(int loc1, int loc2, int cols) {
    int r1 = loc1 / cols, c1 = loc1 % cols;
    int r2 = loc2 / cols, c2 = loc2 % cols;
    return std::abs(r1 - r2) + std::abs(c1 - c2);
}

int compute_scheduler_budget_ms(int time_limit, int map_area)
{
    if (map_area <= 10000)
        return std::max(5, time_limit / 8 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
    if (map_area <= 100000)
        return std::max(5, time_limit / 4 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
    return std::max(5, time_limit / 3 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
}

// Inline distance lookup. Small maps: get_h (O(1) after warm-up). Large
// maps: get_h degrades to Manhattan (utils.cpp is_large_map), which
// mis-prices tasks across walls (orz detour p90 3.4x) — use the ALT
// landmark lower bound instead (P0a; exact tables are reserved for A*).
inline int fast_dist(SharedEnvironment* env, int from, int to) {
    if (DefaultPlanner::is_large_map(env) && DPFork::DistOracle::enabled() &&
        DPFork::DistOracle::alt_queries_enabled()) {
        return DPFork::DistOracle::alt_h(env, from, to);
    }
    return DefaultPlanner::get_h(env, from, to);
}

// [CHAIN_TAIL] Counterfactual probe (LORR_CHAIN_TAIL, default OFF). Answers one
// question: does the Manhattan-priced errand chain tail actually CHANGE the
// argmin? If it rarely does, a distance kernel cannot pay and the portal work
// is dead. OFF is one cached branch; nothing below allocates when OFF.
namespace { DPFork::ChainTail::Summary& ct_summary() {
    static DPFork::ChainTail::Summary s; return s; } }

std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

// ---- ATPP-style lag-triggered reassignment (custom route only) ----
// Per-assignment record of when a task was handed out and at what estimated
// makespan, so realized lag can be measured later (see src/reassignment.h).
// The DEFAULT route is excluded: its free-task bookkeeping lives inside
// DefaultPlanner (protected functionality we must not mutate from outside).
struct AssignMeta {
    int task;
    int t_assign;
    long long h0;
};
std::unordered_map<int, AssignMeta> g_assign_meta;
bool g_reassign_enabled = true;

struct EarlyFinishReservation {
    int task;
    int t_reserved;
};
std::unordered_map<int, EarlyFinishReservation> g_early_finish_reservations;

struct A0SchedulePublication {
    bool enabled;
    std::vector<int>& shared_schedule;
    const std::vector<int>& deterministic_schedule;

    ~A0SchedulePublication() {
        if (enabled) shared_schedule = deterministic_schedule;
    }
};

// ---- I2: frozen-aware scheduling (2026 stochastic delay model) ----
// "Never park tasks on frozen servers": agents frozen for >= 2 consecutive
// episodes are skipped at assignment time, so the task stays in the queue
// for a mobile agent next episode instead of parking ~E[remaining] ticks.
// Episode-granularity streaks from the env snapshot keep this legal in the
// scheduler track, where Executor.cpp is organizer-owned and DelayClock is
// never fed. LORR_FROZEN_SCHED=off disables (A/B; unset in evaluation).
std::vector<int> g_frozen_episodes;
bool g_frozen_sched_enabled = false;
int g_agent_cap = 0;  // 0 = uncapped; see initialize()  // see initialize(): on only via LORR_FROZEN_SCHED=on
// LORR_DYN_CAP (opt-in, default OFF): pick the active working-set by NEED
// (nearest to a free task) instead of by id. g_capped[i]!=0 => park agent i.
bool g_dyn_cap = false;
std::vector<char> g_capped;
inline bool is_capped(int id) {
    if (g_agent_cap <= 0) return false;
    if (g_dyn_cap && id >= 0 && id < static_cast<int>(g_capped.size()))
        return g_capped[id] != 0;
    return id >= g_agent_cap;
}
constexpr int kFrozenEpisodeThreshold = 2;

void update_frozen_episodes(SharedEnvironment* env) {
    g_frozen_episodes.resize(env->num_of_agents, 0);
    for (int i = 0; i < env->num_of_agents; ++i) {
        if (env->curr_states.at(i).delay.inDelay) {
            g_frozen_episodes[i]++;
        } else {
            g_frozen_episodes[i] = 0;
        }
    }
}

bool sched_long_frozen(int agent) {
    return g_frozen_sched_enabled &&
           agent < static_cast<int>(g_frozen_episodes.size()) &&
           g_frozen_episodes[agent] >= kFrozenEpisodeThreshold;
}
// NB: an E[remaining] penalty on a frozen agent's reassignment-cost row was
// considered and dropped — a full-row constant cancels in the Hungarian
// matching (row potentials), and the ceiling model showed naive
// reassignment is value-destroying. The effective lever is refusing NEW
// assignments to frozen agents (below) so tasks queue for mobile agents.

long long task_cost(SharedEnvironment* env, int agent_loc, const Task& t, int cols) {
    if (t.locations.empty()) return 0;
    long long c = fast_dist(env, agent_loc, t.locations[0]);
    for (size_t w = 1; w < t.locations.size(); ++w) {
        c += (g_precomputed || DPFork::ChainTail::exact_enabled())
                 ? fast_dist(env, t.locations[w-1], t.locations[w])
                 : manhattan(t.locations[w-1], t.locations[w], cols);
    }
    return c;
}

long long apply_task_age(SharedEnvironment* env, const Task& task,
                         long long cost) {
    return DPFork::SchedExtras::apply_task_age(
        cost, env->curr_timestep, task.t_revealed,
        DPFork::SchedExtras::task_age_w());
}

void record_assignments(SharedEnvironment* env, const std::vector<int>& sched) {
    for (int i = 0; i < env->num_of_agents && i < static_cast<int>(sched.size()); ++i) {
        int t = sched[i];
        if (t < 0) {
            g_assign_meta.erase(i);
            continue;
        }
        auto it = g_assign_meta.find(i);
        if (it != g_assign_meta.end() && it->second.task == t) continue;
        auto tp = env->task_pool.find(t);
        if (tp == env->task_pool.end()) {
            g_assign_meta.erase(i);
            continue;
        }
        long long h0 = task_cost(env, env->curr_states.at(i).location,
                                 tp->second, env->cols);
        g_assign_meta[i] = {t, env->curr_timestep, h0};
    }
}

// maze/room pre-open errand rematch module (LORR_MAZE_PREOPEN_REMATCH, default
// OFF). Built once by ensure_init(); min_bottleneck_cells is set per signature
// before each rematch (maze=3 reference; room=1 to price 1-wide doors).
static dp_fork::preopen::PreopenRematch g_preopen_rematch;
static bool g_preopen_banner_done = false;

// orz/iron parallel batch pre-open rematch (LORR_PREOPEN_BATCH, default OFF):
// rotating, window-budgeted, multi-threaded batch Hungarian over unopened tasks.
// Window-atomic (a deadline breach discards the whole window = byte-identical
// no-op) and thread-invariant (worker count changes speed, never the result).
static dp_fork::preopen::BatchPreopenRematch g_preopen_batch;
static bool g_preopen_batch_banner_done = false;

void reconcile_preopen_ledgers(SharedEnvironment* env,
                               const std::vector<int>& sched) {
    std::unordered_set<int> assigned_now;
    for (int agent = 0; agent < static_cast<int>(sched.size()); ++agent) {
        if (sched[agent] < 0) continue;
        assigned_now.insert(sched[agent]);
        free_agents.erase(agent);
    }
    free_tasks.clear();
    for (const auto& entry : env->task_pool) {
        const Task& task = entry.second;
        if (task.t_completed < 0 && task.idx_next_loc == 0 &&
            !task.locations.empty() &&
            assigned_now.find(entry.first) == assigned_now.end()) {
            free_tasks.insert(entry.first);
        }
    }
}

bool try_preopen_batch_plan(SharedEnvironment* env, std::vector<int>& sched,
                            TimePoint endtime) {
    if (!g_reassign_enabled || std::chrono::steady_clock::now() > endtime)
        return false;
    if (!PreopenBatchGate::enabled(env) || !preopen_batch_eligible(env))
        return false;

    g_preopen_batch.batch_n = PreopenBatchGate::batch_n();
    g_preopen_batch.threads = PreopenBatchGate::batch_threads();
    g_preopen_batch.window_ms = PreopenBatchGate::batch_window_ms();
    g_preopen_batch.churn_budget = PreopenBatchGate::churn_budget();
    static const double relative_margin = [] {
        const char* value = std::getenv("LORR_PREOPEN_RELMARGIN");
        return (value != nullptr && *value != '\0') ? std::atof(value) : 0.0;
    }();
    g_preopen_batch.rel_margin_pct = relative_margin;
    g_preopen_batch.excluded_agents.clear();
    for (int agent = 0; agent < env->num_of_agents; ++agent) {
        if (is_capped(agent)) g_preopen_batch.excluded_agents.insert(agent);
    }

    g_preopen_batch.rematch(env, sched, endtime);
    reconcile_preopen_ledgers(env, sched);
    if (!g_preopen_batch_banner_done) {
        g_preopen_batch_banner_done = true;
        std::cerr << "[PREOPEN_BATCH] active map="
                  << DPFork::identify_map(env).name
                  << " batch_n=" << g_preopen_batch.batch_n
                  << " threads=" << g_preopen_batch.threads
                  << " window_ms=" << g_preopen_batch.window_ms
                  << " churn=" << g_preopen_batch.churn_budget
                  << " agents=" << env->num_of_agents << "\n";
    }
    return true;
}

void refine_assignments(SharedEnvironment* env, std::vector<int>& sched,
                        TimePoint endtime) {
    if (!g_reassign_enabled) return;
    if (std::chrono::steady_clock::now() > endtime) return;

    // maze/room pre-open errand rematch: when the gate is ON and the map is an
    // eligible maze/room signature, REPLACE the ATPP/steal-all body below with a
    // joint Hungarian rematch over all unopened tasks that prices directional
    // corridor congestion (Takahiro P11 dynamic_preopen_rematch). The deadline
    // is honored atomically inside rematch() -- a breach leaves sched untouched.
    // When the gate is OFF this branch is skipped and the incumbent body runs
    // byte-identically.
    // Gate: env override (LORR_MAZE_PREOPEN_REMATCH) wins in BOTH directions;
    // else the per-signature default POLICY resolve_map_default() -- maze
    // PINNED ON, room DEMOTED TO OFF (2026-07-17). Eval receipt 6a58ba4f
    // (e82e0fe): the room signature generalization made this pin fire on the
    // hidden rooms for the FIRST time ([Invalid Schedules] newly on room-A/B)
    // and cost room-A -49% / room-B -39%; see resolve_map_default's comment
    // in preopen_rematch_gate.h. LORR_MAZE_PREOPEN_REMATCH=off disables maze;
    // =on remains the room experiment arm.
    const int preopen_map_default = PreopenRematchGate::resolve_map_default(
        DPFork::has_maze_wall_signature(env),
        DPFork::has_room_wall_signature(env));
    if (PreopenRematchGate::resolve(PreopenRematchGate::env_override(),
                                    preopen_map_default) &&
        preopen_eligible(env)) {
        g_preopen_rematch.min_bottleneck_cells =
            DPFork::has_room_wall_signature(env) ? 1 : 3;
        // LORR_PREOPEN_TAILW: weight of the task's INTERNAL chain legs in the
        // rematch cost (0 = reference rematch_pickup, pickup-distance only;
        // 1 = rematch_completion, price the full chain). Chain-heavy hidden
        // instances (maze-A hypothesis) want 1. Cached once; default 0.
        static const double tailw = [] {
            const char* p = std::getenv("LORR_PREOPEN_TAILW");
            return (p != nullptr && *p != '\0') ? std::atof(p) : 0.0;
        }();
        g_preopen_rematch.tail_weight = tailw;
        g_preopen_rematch.rematch(env, sched, endtime);
        // Reconcile dp_fork's file-static ledgers with the rematched schedule.
        // The incumbent body maintains free_tasks/free_agents via two-pass
        // bookkeeping; our replacement MUST too. Otherwise a task assigned here
        // lingers in free_tasks after it completes and leaves task_pool, and a
        // later tick dereferences the auto-inserted empty Task
        // (env->task_pool[stale_id].locations[0] == *nullptr) -> SEGV, plus the
        // framework logs "already opened/finished/assigned" schedule errors.
        reconcile_preopen_ledgers(env, sched);
        if (!g_preopen_banner_done) {
            g_preopen_banner_done = true;
            std::cerr << "[PREOPEN_REMATCH] active map="
                      << (DPFork::has_room_wall_signature(env) ? "room" : "maze")
                      << " extw=" << g_preopen_rematch.externality_weight
                      << " minbtl=" << g_preopen_rematch.min_bottleneck_cells
                      << " agents=" << env->num_of_agents << "\n";
        }
        return;
    }

    const int cols = env->cols;

    // 1. Collect lagging agents whose task is still swappable (unopened).
    std::vector<Reassignment::LagEntry> lags;
    for (const auto& [agent, meta] : g_assign_meta) {
        if (agent >= static_cast<int>(sched.size()) || sched[agent] != meta.task)
            continue;
        auto tp = env->task_pool.find(meta.task);
        if (tp == env->task_pool.end()) continue;
        const Task& t = tp->second;
        if (t.idx_next_loc != 0) continue;  // opened: locked by the framework
        if (t.locations.empty()) continue;
        long long remaining = fast_dist(
            env, env->curr_states.at(agent).location, t.locations[0]);
        if (remaining < Reassignment::kMinPickupDistForSwap) continue;
        lags.push_back({agent, Reassignment::compute_lag(
            env->curr_timestep, meta.t_assign, meta.h0, remaining)});
    }
    // EVERY-STEP STEALING (LORR_STEAL_ALL, default OFF): the audit's NMS
    // every-step re-optimization. The default ATPP path keeps only the worst
    // lag>=kMinLag laggers (select_laggers); steal-all instead re-matches ALL
    // not-started agents collected above (no lag floor), capped at
    // kMaxStealAll so the Hungarian stays inside budget. The "about to open"
    // safety guard (kMinPickupDistForSwap) is enforced above for BOTH paths —
    // a swap racing the open is silently nulled by the validator.
    auto laggers =
        Reassignment::steal_all_enabled()
            ? Reassignment::select_steal_all(lags, Reassignment::kMaxStealAll)
            : Reassignment::select_laggers(lags, Reassignment::kMaxLaggers,
                                           Reassignment::kMinLag);
    if (laggers.empty()) return;
    if (laggers.size() < 2 && free_tasks.empty()) return;

    // 2. Columns: laggers' current tasks plus nearby free tasks
    //    (Manhattan pre-rank; final scoring below uses fast_dist).
    std::vector<int> col_tasks;
    std::unordered_set<int> col_set;
    for (const auto& L : laggers) {
        if (col_set.insert(sched[L.agent]).second)
            col_tasks.push_back(sched[L.agent]);
    }
    for (const auto& L : laggers) {
        int aloc = env->curr_states.at(L.agent).location;
        std::vector<std::pair<int,int>> cand;  // (manhattan, task_id)
        cand.reserve(free_tasks.size());
        for (int ft : free_tasks) {
            auto tp = env->task_pool.find(ft);
            if (tp == env->task_pool.end() || tp->second.locations.empty())
                continue;
            cand.push_back({manhattan(aloc, tp->second.locations[0], cols), ft});
        }
        int k = std::min(static_cast<int>(cand.size()),
                         Reassignment::kCandidatesPerLagger);
        std::partial_sort(cand.begin(), cand.begin() + k, cand.end());
        for (int ci = 0; ci < k; ++ci) {
            if (col_set.insert(cand[ci].second).second)
                col_tasks.push_back(cand[ci].second);
        }
    }
    if (col_tasks.size() < laggers.size()) return;  // hungarian needs rows<=cols

    // 3. Cost matrix (deadline-checked: cold fast_dist can expand a BFS).
    const size_t R = laggers.size(), C = col_tasks.size();
    std::vector<std::vector<long long>> costm(R, std::vector<long long>(C, 0));
    for (size_t r = 0; r < R; ++r) {
        if (std::chrono::steady_clock::now() > endtime) return;
        int aloc = env->curr_states.at(laggers[r].agent).location;
        for (size_t c = 0; c < C; ++c) {
            costm[r][c] = task_cost(env, aloc, env->task_pool.at(col_tasks[c]), cols);
        }
    }

    // 4. Solve; apply only on strict total improvement (hysteresis — every
    //    goal change forces a guide-path rebuild in the planner).
    long long cur_total = 0;
    for (size_t r = 0; r < R; ++r) {
        for (size_t c = 0; c < C; ++c) {
            if (col_tasks[c] == sched[laggers[r].agent]) {
                cur_total += costm[r][c];
                break;
            }
        }
    }
    auto asg = Reassignment::hungarian(costm);
    long long new_total = 0;
    for (size_t r = 0; r < R; ++r) new_total += costm[r][asg[r]];
    if (cur_total - new_total < Reassignment::kMinTotalGain) return;

    // Two-pass free-task bookkeeping: a task released by one lagger may be
    // taken by another in the same solve.
    std::unordered_set<int> released, taken;
    for (size_t r = 0; r < R; ++r) {
        int agent = laggers[r].agent;
        int t_old = sched[agent];
        int t_new = col_tasks[asg[r]];
        if (t_new == t_old) continue;
        released.insert(t_old);
        taken.insert(t_new);
        SolverStats::inc(SolverStats::kReassignSwaps);
        sched[agent] = t_new;
        g_assign_meta[agent] = {t_new, env->curr_timestep, costm[r][asg[r]]};
    }
    for (int t : taken) free_tasks.erase(t);
    for (int t : released) {
        if (taken.count(t) == 0) free_tasks.insert(t);
    }
}

bool early_finish_task_is_unassigned(SharedEnvironment* env, int task_id) {
    auto it = env->task_pool.find(task_id);
    return it != env->task_pool.end() &&
           !it->second.locations.empty() &&
           it->second.idx_next_loc == 0 &&
           it->second.agent_assigned < 0;
}

void release_early_finish_task(SharedEnvironment* env, int task_id) {
    if (early_finish_task_is_unassigned(env, task_id)) {
        free_tasks.insert(task_id);
    }
}

int apply_early_finish_reservations(SharedEnvironment* env,
                                    std::vector<int>& sched) {
    if (!DPFork::SchedExtras::early_finish_enabled()) return 0;
    const int ttl = std::max(kEarlyFinishMinReserveTtl,
                             DPFork::SchedExtras::early_finish_dist() + 1);
    int applied = 0;
    for (auto it = g_early_finish_reservations.begin();
         it != g_early_finish_reservations.end();) {
        const int agent = it->first;
        const int task = it->second.task;
        const bool bad_agent =
            agent < 0 || agent >= env->num_of_agents ||
            agent >= static_cast<int>(sched.size()) ||
            agent >= static_cast<int>(env->curr_task_schedule.size());
        const bool expired = env->curr_timestep - it->second.t_reserved > ttl;
        if (bad_agent || expired || !early_finish_task_is_unassigned(env, task)) {
            if (!bad_agent) release_early_finish_task(env, task);
            it = g_early_finish_reservations.erase(it);
            continue;
        }
        const bool agent_free = env->curr_task_schedule[agent] < 0 &&
                                sched[agent] < 0 &&
                                free_agents.count(agent) > 0;
        if (!agent_free) {
            ++it;
            continue;
        }
        if (sched_long_frozen(agent) ||
            (is_capped(agent))) {
            release_early_finish_task(env, task);
            it = g_early_finish_reservations.erase(it);
            continue;
        }
        sched[agent] = task;
        free_agents.erase(agent);
        free_tasks.erase(task);
        it = g_early_finish_reservations.erase(it);
        ++applied;
    }
    return applied;
}

int reserve_early_finish_tasks(SharedEnvironment* env, TimePoint endtime) {
    if (!DPFork::SchedExtras::early_finish_enabled()) return 0;
    if (free_tasks.empty()) return 0;
    const int max_dist = DPFork::SchedExtras::early_finish_dist();
    if (max_dist <= 0) return 0;

    std::unordered_set<int> reserved_tasks;
    for (const auto& kv : g_early_finish_reservations) {
        reserved_tasks.insert(kv.second.task);
    }

    const DPFork::SchedExtras::PickupPressure pickup_pressure =
        DPFork::SchedExtras::scheduler_congestion_enabled()
            ? DPFork::SchedExtras::make_pickup_pressure(env, 1)
            : DPFork::SchedExtras::PickupPressure();

    int reserved = 0;
    for (int agent = 0; agent < env->num_of_agents; ++agent) {
        if (std::chrono::steady_clock::now() > endtime) break;
        if (free_tasks.empty()) break;
        if (g_early_finish_reservations.count(agent) > 0) continue;
        if (sched_long_frozen(agent)) continue;
        if (is_capped(agent)) continue;
        if (agent >= static_cast<int>(env->curr_task_schedule.size()) ||
            agent >= static_cast<int>(env->curr_states.size())) {
            continue;
        }
        const int current_task = env->curr_task_schedule[agent];
        if (current_task < 0) continue;
        auto current_it = env->task_pool.find(current_task);
        if (current_it == env->task_pool.end()) continue;
        const Task& current = current_it->second;
        if (current.idx_next_loc < 0 ||
            current.idx_next_loc >= static_cast<int>(current.locations.size())) {
            continue;
        }
        const int finish_loc = current.locations[current.idx_next_loc];
        const long long dist_to_finish =
            fast_dist(env, env->curr_states.at(agent).location, finish_loc);
        if (!DPFork::SchedExtras::early_finish_candidate(
                current.idx_next_loc, static_cast<int>(current.locations.size()),
                dist_to_finish, max_dist)) {
            continue;
        }

        int best_task = -1;
        long long best_cost = 0;
        std::vector<int> tasks(free_tasks.begin(), free_tasks.end());
        std::sort(tasks.begin(), tasks.end());
        for (int task_id : tasks) {
            if (std::chrono::steady_clock::now() > endtime) break;
            if (reserved_tasks.count(task_id) > 0) continue;
            if (!early_finish_task_is_unassigned(env, task_id)) continue;
            const Task& task = env->task_pool.at(task_id);
            const long long cost = apply_task_age(
                env, task,
                task_cost(env, finish_loc, task, env->cols) +
                    DPFork::SchedExtras::assignment_pickup_bias(
                        env, pickup_pressure, task.locations[0]));
            if (best_task < 0 || cost < best_cost ||
                (cost == best_cost && task_id < best_task)) {
                best_task = task_id;
                best_cost = cost;
            }
        }
        if (best_task < 0) continue;
        g_early_finish_reservations[agent] =
            EarlyFinishReservation{best_task, env->curr_timestep};
        reserved_tasks.insert(best_task);
        free_tasks.erase(best_task);
        ++reserved;
    }
    return reserved;
}

} // namespace


void TaskScheduler::initialize(int preprocess_time_limit)
{
    if (atlas::integration::controller_is_atlas()) {
        atlas::integration::controller_initialize(env, preprocess_time_limit);
        return;
    }
    g_early_finish_reservations.clear();

    // Step 1: Initialize default scheduler infrastructure
    int limit = preprocess_time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);

    // Step 2: Classify map from env->map_name (available at preprocessing)
    // Competition data: default scheduler wins on fulfill/warehouse/sortation maps.
    // Custom scheduler wins on random/city/game/maze/room maps.
    int total_cells = env->rows * env->cols;
    int walkable = 0;
    for (int i = 0; i < total_cells; ++i) {
        if (env->map[i] == 0) walkable++;
    }

    // Classify map by structure analysis (computed during preprocessing).
    // Count corridor cells (walkable cells with exactly 2 walkable neighbors).
    // Warehouse/sortation maps have structured aisles → high corridor fraction.
    // From competition data: default scheduler wins on fulfill (corridor) maps,
    // custom wins on open maps.
    int corridor_cells = 0;
    int moves[4] = {1, env->cols, -1, -env->cols};
    for (int loc = 0; loc < total_cells; ++loc) {
        if (env->map[loc] != 0) continue;
        int col = loc % env->cols;
        int nb = 0;
        for (int d = 0; d < 4; ++d) {
            // Horizontal moves must not wrap across row boundaries.
            if (d == 0 && col == env->cols - 1) continue;
            if (d == 2 && col == 0) continue;
            int next = loc + moves[d];
            if (next >= 0 && next < total_cells && env->map[next] == 0) nb++;
        }
        if (nb == 2) corridor_cells++;
    }
    double corridor_ratio = static_cast<double>(corridor_cells) / std::max(1, walkable);

    g_use_default_scheduler =
        SchedulerPolicy::use_default_scheduler(corridor_ratio, walkable);

    // A/B experiment override (read once at init; unset in evaluation, so
    // production always follows the policy above): LORR_SCHEDULER=default|custom
    const char* force = std::getenv("LORR_SCHEDULER");
    if (force != nullptr) {
        if (std::strcmp(force, "default") == 0) g_use_default_scheduler = true;
        if (std::strcmp(force, "custom") == 0) g_use_default_scheduler = false;
    }
    g_corridor_custom_probe_active =
        SchedulerPolicy::warehouse_custom_probe_routes_custom(
            SchedulerPolicy::warehouse_custom_probe_enabled(),
            corridor_ratio, walkable);
    if (g_corridor_custom_probe_active) {
        g_use_default_scheduler = false;
    }
    // An explicitly enabled pre-open batch arm replaces the custom scheduler
    // body, so it must not be silently bypassed by the corridor policy's
    // default-scheduler dispatch.
    if (PreopenBatchGate::enabled(env)) {
        g_use_default_scheduler = false;
    }

    // Heap-greedy global assignment (LORR_GLOBAL_ASSIGN, opt-in, default OFF —
    // R3). The L5 bench (tools/bench_sched.cpp) measured the default custom
    // path's arbitrary agent order leaving 8.8-11.2% assignment-cost regret
    // vs the Hungarian optimum; global-greedy order recovers ~70% of it at
    // near-zero cost (verdict BUILD). It REPLACES the TOP_K prefilter inside
    // the CUSTOM route, so an explicit enabled gate forces CUSTOM here.
    // Apply the per-map global-assign default BEFORE the gate reads it. The
    // 140x500 fulfill map ships false so the corridor_ratio policy can keep
    // its DEFAULT route unless LORR_GLOBAL_ASSIGN is explicitly enabled.
    // [CHAIN_TAIL_EXACT] orz pin. The errand chain tail falls to manhattan()
    // whenever the BFS warm-up is skipped (every >90k-cell map: "warm-up
    // skipped (full coverage needs >2048MB)"), while the pickup leg already
    // routes through fast_dist->ALT. orz is 5.4 errands/task at a 4.4x
    // route/Manhattan ratio, so the tail was priced in a currency wrong by 4.4x,
    // 5.4 legs deep -- on our weakest map. Measured: the argmin moves on 44.2%
    // of assignments (chain_tail probe, 1224 decisions, engage_mismatch=0), and
    // repricing is worth +9.02% (ab_bench 8 seeds, CI [+86.5,+121.8], p=0.0078,
    // 8/8, errors 0). Cost is 0.09% of the window (sched 0.33->0.89ms) and the
    // PLANNER GETS FASTER (-0.8%: pibt_rollout -10.3%, guide_astar p95 -41%) --
    // a saner assignment is less work to route. ORZ ONLY: iron/bos/fulfill share
    // the defect but not the errand shape, and each needs its own AB.
    {
        const DPFork::MapConfig ct_mc = DPFork::identify_map(env);
        DPFork::ChainTail::exact_map_default() =
            (ct_mc.name != nullptr && std::strncmp(ct_mc.name, "orz", 3) == 0) ? 1 : 0;
    }
    DPFork::GlobalAssign::map_default() = DPFork::identify_map(env).global_assign;
    if (DPFork::GlobalAssign::enabled()) {
        g_use_default_scheduler = false;
    }

    // Rotation-aware PICKUP cost (LORR_SCHED_ORIENT, opt-in default OFF —
    // R3): the agent→pickup term becomes the exact move+rotation cost from
    // the agent's CURRENT orientation (OrientH) instead of a grid distance.
    // It only refines the CUSTOM route's per-agent ranking (batch/normal
    // paths below), so the gate forces CUSTOM here — the same "turning the
    // knob on must guarantee it runs" rule as global_assign. Apply the
    // per-map default BEFORE the gate reads it, then build OrientH's remap
    // (idempotent with the planner's own OrientH::init; Entry runs the
    // scheduler first) so the table APIs are usable at runtime.
    DPFork::SchedOrient::map_default() = DPFork::identify_map(env).sched_orient;
    if (DPFork::SchedOrient::enabled()) {
        DPFork::SchedOrient::init(env);
        g_use_default_scheduler = false;
    }

    // ANONYMOUS MIN-COST FLOW (LORR_MINCOST_FLOW, opt-in default OFF — R3;
    // 2024 Code-Archive audit, Team Zn): an alternative assignment routine
    // that matches agents to pickup-CELLS anonymously (group free tasks by
    // pickup cell, solve the agent x distinct-cell exact-distance matrix via
    // the Hungarian when sizes permit else an auction/greedy, then bind each
    // cell to its cheapest unused task). When on it REPLACES heap-greedy in
    // the global-assign custom path, so — like LORR_GLOBAL_ASSIGN — it forces
    // CUSTOM here, the only route where the custom assigner runs. (When both
    // are on, min-cost-flow wins the dispatch in plan() below.)
    if (DPFork::SchedExtras::mincost_flow_enabled()) {
        g_use_default_scheduler = false;
    }
    if (DPFork::SchedExtras::early_finish_enabled()) {
        g_use_default_scheduler = false;
    }
    if (DPFork::SchedExtras::task_age_enabled()) {
        g_use_default_scheduler = false;
    }

    // LORR_REASSIGN=off|0 disables the lag-triggered reassignment pass
    // (A/B experiments; unset in evaluation).
    const char* reassign = std::getenv("LORR_REASSIGN");
    if (reassign != nullptr &&
        (std::strcmp(reassign, "off") == 0 || std::strcmp(reassign, "0") == 0)) {
        g_reassign_enabled = false;
    }

    // DEFAULT OFF since the 2026-06-11 knob-verified ablation measured
    // -4.5% (n.s., negative trend) at high delay; LORR_FROZEN_SCHED=on
    // re-enables for experiments.
    {
        const char* fs = std::getenv("LORR_FROZEN_SCHED");
        g_frozen_sched_enabled =
            fs != nullptr &&
            (std::strcmp(fs, "on") == 0 || std::strcmp(fs, "1") == 0);
    }

    // Effective-knob banner: every run's log must PROVE its configuration.
    // (A silent env-propagation gap invalidated a day of ablations.)
    auto onoff = [](const char* name, bool v) {
        std::cerr << " " << name << "=" << (v ? "on" : "off");
    };
    // Agent cap (winner-validated congestion lever): agents with id >=
    // cap never receive NEW tasks; they park at dummy goals and act as
    // movable obstacles. Resolution order: LORR_CAP env > MapConfig.
    {
        g_agent_cap = DPFork::effective_cap_agents(DPFork::identify_map(env), env->num_of_agents);
        if (const char* p = std::getenv("LORR_CAP")) g_agent_cap = std::atoi(p);
        if (g_agent_cap < 0) g_agent_cap = 0;
        if (const char* p = std::getenv("LORR_DYN_CAP"))
            g_dyn_cap = (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }

    // Cap-consistency seal (latent footgun): g_agent_cap is honored ONLY on the
    // custom route — DefaultPlanner::schedule_plan never reads it — so a capped
    // map routed to DEFAULT silently drops its cap (room +46.75 / orz +7.97%
    // would vanish). Force CUSTOM whenever the effective cap is active. No-op
    // today (every capped map already routes custom: room walkable<10000,
    // orz/iron corridor_ratio<0.5) but seals the footgun against a threshold/
    // ratio drift or a future capped corridor map. Placed AFTER g_agent_cap is
    // resolved (LORR_CAP) and after the route overrides above, so it wins.
    if (SchedulerPolicy::cap_requires_custom(g_agent_cap, env->num_of_agents)) {
        g_use_default_scheduler = false;
    }

    {
        // fw/restarts map defaults BEFORE the banner (effective states).
        auto mc0 = DPFork::identify_map(env);
        DPFork::fw_map_default() = mc0.fw;
        DPFork::fw_ms_map_default() = mc0.fw_ms_cap;
        DPFork::fw_replan_cap_map_default() = mc0.fw_replan_cap;
        DPFork::Restarts::map_default() = mc0.restarts;
        DPFork::DelayState::rot_rank_map_default() = mc0.rot_rank;
        DPFork::TurnPenalty::map_default_w() = mc0.turn_w;
        DPFork::guide_par_map_default() = mc0.guide_par;
        DPFork::guide_par_batch_map_default() = mc0.guide_par_batch;
        DPFork::guide_par_below_large_gate_map_default() = mc0.guide_par_below_large_gate;
        DPFork::StaticGuide::guide_share_map_default() = mc0.guide_share;
        DPFork::GuideAdmission::admit_fill_map_default() = mc0.guide_admit_fill;
    }
    // LaneField init BEFORE the banner so lanes= prints the EFFECTIVE
    // (map-default-resolved) state.
    DPFork::LaneField::instance().init(env, DPFork::identify_map(env));
    // Cross-map guidance-transfer feature diagnostic (LORR_GUIDE_TRANSFER,
    // default OFF; NOVEL_ARCHITECTURE_PROPOSALS 5.5). When armed, print once the
    // 8x8 tile structural-feature summary that scripts/ggo/transfer.py uses to
    // warm-start a target map's CMA -- so the offline features can be validated
    // against the real eval map. Pure read + stderr; changes no decision.
    if (DPFork::GuideTransfer::enabled()) {
        const int rows = env->rows, cols = env->cols;
        std::vector<std::uint8_t> walk(env->map.size());
        for (std::size_t i = 0; i < env->map.size(); ++i)
            walk[i] = (env->map[i] == 0) ? 1 : 0;
        const auto tf = DPFork::GuideTransfer::tile_features(rows, cols, walk, 8);
        double mw = 0, md = 0, mo = 0;
        int nonempty = 0;
        for (const auto& t : tf) {
            if (t.free_cells > 0) { mw += t.corridor_width; md += t.free_degree; ++nonempty; }
            mo += t.obstacle_frac;
        }
        if (nonempty > 0) { mw /= nonempty; md /= nonempty; }
        if (!tf.empty()) mo /= tf.size();
        std::cerr << "[GTRANSFER] tiles=" << tf.size() << " nonempty=" << nonempty
                  << " mean_corridor_w=" << mw << " mean_degree=" << md
                  << " mean_obstacle_frac=" << mo << std::endl;
    }
    // Articulation-point hierarchical decomposition diagnostic (LORR_HIER,
    // default OFF; NOVEL_ARCHITECTURE_PROPOSALS 5.3). When armed, decompose the
    // map once and print the region/portal summary -- the articulation cells it
    // finds ARE the junctions a future junction-focus / lane pass would target.
    // Pure read + stderr; changes no decision.
    if (DPFork::Hier::enabled()) {
        const int rows = env->rows, cols = env->cols;
        std::vector<std::uint8_t> walk(env->map.size());
        for (std::size_t i = 0; i < env->map.size(); ++i)
            walk[i] = (env->map[i] == 0) ? 1 : 0;
        const DPFork::Hier::Decomp dec = DPFork::Hier::decompose(rows, cols, walk);
        int largest = 0;
        std::vector<int> sizes(dec.num_regions, 0);
        for (const int rg : dec.region)
            if (rg >= 0 && rg < dec.num_regions) ++sizes[rg];
        for (const int s : sizes) largest = std::max(largest, s);
        std::cerr << "[HIER] regions=" << dec.num_regions
                  << " portals=" << dec.num_articulation
                  << " largest_region_cells=" << largest << std::endl;
    }
    // Static occupancy field (LORR_OCC, default OFF): built HERE alongside the
    // lane field (the first/effective builder; planner.cpp is only a fallback).
    // Guard keeps it idempotent; gate checked inside so OFF costs nothing.
    if (DPFork::OccupancyField::enabled() &&
        !DPFork::OccupancyField::instance().built()) {
        DPFork::OccupancyField::instance().init(env);
    }

    // Congestion map default BEFORE the banner for the same reason: cong=
    // prints the EFFECTIVE (map-default-resolved) state. Idempotent with
    // planner.cpp initialize() (Entry runs the scheduler first).
    DPFork::Congestion::map_default_w() = DPFork::identify_map(env).cong_w;
    // Per-map SM2(b) local guidance (local_phi.h, LORR_PHI): set the per-map
    // default before the banner so phi= prints the EFFECTIVE state. Pinned
    // rand-only (tie-mode); the planner sets the same default (idempotent).
    DPFork::LocalPhi::map_default() = DPFork::identify_map(env).local_phi ? 1 : 0;
    // Per-map idle-agent dwell dispersal (idle_dwell.h, LORR_IDLE_DWELL, R3
    // default OFF). Set the per-map default before the banner reads enabled()
    // so it prints the EFFECTIVE state; the planner sets the same default at
    // its own init (Entry runs the scheduler first — idempotent).
    DPFork::IdleDwell::map_default() = DPFork::identify_map(env).idle_dwell;
    // Per-map door-wait pin (room_zones.h, LORR_DOOR_WAIT, R3 default OFF): set
    // the map default before the banner so door_wait= prints the EFFECTIVE state.
    // The planner sets the same default at its own init (idempotent).
    DPFork::RoomZones::door_wait_map_default() =
        DPFork::identify_map(env).door_wait;
    DPFork::RoomZones::door_rot_map_default() =
        DPFork::identify_map(env).door_rot;
    DPFork::DoorDetour::map_default() =
        DPFork::identify_map(env).door_detour;

    std::cerr << "[Knobs]";
    onoff("chain_tail", DPFork::ChainTail::enabled());
    onoff("chain_tail_exact", DPFork::ChainTail::exact_enabled());
    onoff("sched_recall", DPFork::SchedRecall::enabled());
    onoff("reassign", g_reassign_enabled);
    // Pre-open errand rematch: the EFFECTIVE state, resolved through the same
    // policy refine_assignments branches on. Required by the paired harness:
    // scripts/ab_bench.sh asserts each arm names itself in its OWN banner, and
    // without this token neither arm of a preopen A/B can be verified.
    onoff("preopen_rematch",
          PreopenRematchGate::effective(DPFork::has_maze_wall_signature(env),
                                        DPFork::has_room_wall_signature(env)));
    onoff("preopen_batch", PreopenBatchGate::enabled(env));
    onoff("frozen_sched", g_frozen_sched_enabled);
    onoff("warehouse_custom", SchedulerPolicy::warehouse_custom_probe_enabled());
    {
        const char* p = std::getenv("LORR_PLANNER");
        const char* e = std::getenv("LORR_EXEC");
        const char* d = std::getenv("LORR_DELAY_AWARE");
        const char* eb = std::getenv("LORR_EXEC_BYPASS");
        const char* fc = std::getenv("LORR_FW_CAP");
        auto off = [](const char* s) {
            return s != nullptr && (std::strcmp(s, "off") == 0 || std::strcmp(s, "0") == 0);
        };
        auto on = [](const char* s) {
            return s != nullptr && (std::strcmp(s, "on") == 0 || std::strcmp(s, "1") == 0);
        };
        auto nonnegative_value_or = [](const char* env_name, const char* fallback) {
            const char* value = std::getenv(env_name);
            if (value == nullptr || value[0] == '\0') return fallback;
            char* end = nullptr;
            const long parsed = std::strtol(value, &end, 10);
            return end != value && parsed >= 0 ? value : fallback;
        };
        onoff("fork_planner", !(p && std::strcmp(p, "default") == 0));
        onoff("fork_exec", !(e && std::strcmp(e, "default") == 0));
        onoff("exec_stage_kernel",
              DPFork::ExecutorStageRuntime::enabled_from_value(std::getenv(
                  DPFork::ExecutorStageRuntime::kEnvironmentVariable)));
        onoff("delay_aware", on(d));
        // EFFECTIVE, not the env intent: the per-map `run:` pin is what ships
        // (the evaluation server sets no environment), and an explicitly-set
        // LORR_ROVNOU overrides it in both directions. Printing the env intent
        // here would make `bench.sh --expect rovnou=on` fail on a pinned map
        // that is, in fact, driving. See rovnou/static/ship_pin.h.
        {
            const char* rovnou_env = std::getenv("LORR_ROVNOU");
            const bool env_set = rovnou_env != nullptr && *rovnou_env != '\0';
            const rovnou::ResolvedMapProfile ship =
                rovnou::lookup_map_profile(env->rows, env->cols);
            onoff("rovnou", rovnou::pin_enabled(env_set, on(rovnou_env),
                                                ship.matched, ship.run));
        }
        onoff("rovnou_slow", on(std::getenv("LORR_ROVNOU_SLOW")));
        onoff("rovnou_mid", on(std::getenv("LORR_ROVNOU_MID")));
        onoff("rovnou_fast", on(std::getenv("LORR_ROVNOU_FAST")));
        onoff("rovnou_exec", on(std::getenv("LORR_ROVNOU_EXEC")));
        onoff("rovnou_window", on(std::getenv("LORR_ROVNOU_WINDOW")));
        onoff("rovnou_region", on(std::getenv("LORR_ROVNOU_REGION")));
        // Opt-OUT: unset means ON (the executor-contract fix). The banner must
        // report the RESOLVED value or an engaged arm reads as a null one.
        const char* exec_compat_env = std::getenv("LORR_ROVNOU_EXEC_COMPAT");
        onoff("rovnou_exec_compat",
              exec_compat_env == nullptr || on(exec_compat_env));
        onoff("stage_trace", on(std::getenv("LORR_STAGE_TRACE")));
        onoff("rovnou_rot_commit",
              on(std::getenv("LORR_ROVNOU_ROT_COMMIT")));
        onoff("rovnou_heat", on(std::getenv("LORR_ROVNOU_HEAT")));
        onoff("ori_h", on(std::getenv("LORR_ROVNOU_ORI_H")));
        onoff("atlas_tax", on(std::getenv("LORR_ATLAS_TAX")));
        onoff("rovnou_deadline", on(std::getenv("LORR_ROVNOU_DEADLINE")));
        onoff("rovnou_guide_commit",
              on(std::getenv("LORR_ROVNOU_GUIDE_COMMIT")));
        onoff("rovnou_head_only", on(std::getenv("LORR_ROVNOU_HEAD_ONLY")));
        onoff("rovnou_turn_cost", on(std::getenv("LORR_ROVNOU_TURN_COST")));
        onoff("rovnou_portal", on(std::getenv("LORR_ROVNOU_PORTAL")));
        onoff("rovnou_portal_price",
              on(std::getenv("LORR_ROVNOU_PORTAL_PRICE")));
        std::cerr << " rovnou_portal_price_lambda="
                  << nonnegative_value_or("LORR_ROVNOU_PORTAL_PRICE_LAMBDA", "4");
        std::cerr << " rovnou_kstar_init=" << nonnegative_value_or("LORR_ROVNOU_KSTAR_INIT", "0");
        std::cerr << " rovnou_push_bound=" << nonnegative_value_or("LORR_ROVNOU_PUSH_BOUND", "4000");
        std::cerr << " rovnou_staged_depth=" << nonnegative_value_or("LORR_ROVNOU_STAGED_DEPTH", "3");
        std::cerr << " rovnou_burst_threads=" << nonnegative_value_or("LORR_ROVNOU_BURST_THREADS", "1");
        std::cerr << " rovnou_flow_threads=" << nonnegative_value_or("LORR_ROVNOU_FLOW_THREADS", "1");
        std::cerr << " rovnou_deadline_units_per_ms=" << nonnegative_value_or("LORR_ROVNOU_DEADLINE_UNITS_PER_MS", "20000");
        std::cerr << " rovnou_flow_batch=" << nonnegative_value_or("LORR_ROVNOU_FLOW_BATCH", "0");
        std::cerr << " atlas_tax_every=" << nonnegative_value_or("LORR_ATLAS_TAX_EVERY", "1");
        // predict_hold (LORR_PREDICT_HOLD, opt-in default OFF): the ORDER-SAFE
        // (a)-half of delay-aware alone -- window-sim holds long-frozen agents
        // so predicted_states stop reporting phantom progress. Env-intent
        // pattern like delay_aware above (executor gate is a TU-local static).
        {
            const char* ph = std::getenv("LORR_PREDICT_HOLD");
            onoff("predict_hold", ph != nullptr && (std::strcmp(ph, "on") == 0 ||
                                                    std::strcmp(ph, "1") == 0));
        }
        // Safe congestion-bypass (LORR_EXEC_BYPASS, R2 opt-in default OFF). A
        // FRESH knob (NOT the tainted LORR_DELAY_AWARE): the re-engineered I1
        // executor bypass gated by the L6 invalid-action checker
        // (src/dp_fork/action_check.h). Mirrors the env-intent pattern of the
        // delay_aware line above (the executor gate is a TU-local static, not
        // exported); verify_knobs.py gives it "opt-in" semantics.
        onoff("exec_bypass", eb != nullptr && (std::strcmp(eb, "on") == 0 ||
                                               std::strcmp(eb, "1") == 0));
        onoff("btpg_switch", DPFork::BTPG::enabled());
        // Use the REAL gates — a duplicated reimplementation here went
        // stale when the defaults flipped and made the banner lie.
        onoff("planner_delay", DPFork::DelayState::planner_delay_enabled());
        onoff("rot_rank", DPFork::DelayState::rot_rank_enabled());
        onoff("fw_cap", !off(fc));
        onoff("fw", DPFork::fw_enabled());
        onoff("fw_realloc", DPFork::FWRealloc::enabled());
        onoff("fw_noprice", DPFork::StaticGuide::fw_noprice_enabled());
        onoff("fw_jacobi", DPFork::fw_jacobi_enabled());
        onoff("fw_multistart", DPFork::fw_multistart_enabled());
        std::cerr << " fw_ms=" << DPFork::fw_ms_cap();
        onoff("oracle", DPFork::DistOracle::enabled());
        onoff("goal_bfs", DPFork::DistOracle::goal_bfs_enabled());
        onoff("goal_bfs_prefetch", DPFork::GoalBfsPrefetch::enabled());
        std::cerr << " goal_bfs_prefetch_threads="
                  << DPFork::GoalBfsPrefetch::threads();
        std::cerr << " alt_k=" << DPFork::DistOracle::alt_k();
        std::cerr << " alt_sel=" << DPFork::DistOracle::alt_selection_name();
        onoff("alt_subset", DPFork::AltSubset::enabled());
        // REAL gate (see comment above): the same function orient_h.h
        // h() dispatches on.
        onoff("orient", DPFork::OrientH::enabled());
        // REAL gate again: the same function lane_field.h init() dispatches
        // on (and a later change set's rankers will consult).
        onoff("lanes", DPFork::LaneField::enabled());
        std::cerr << " cap=" << g_agent_cap;
        // REAL gate (never a duplicated reimplementation — see comment
        // above): the same function planner.cpp dispatches on.
        onoff("epibt", DPFork::EPIBT::enabled());
        onoff("epibt_sa", DPFork::EPIBT::sa_enabled());
        onoff("epibt_commit1", DPFork::EPIBT::commit1_enabled());
        onoff("epibt_flow_op", DPFork::EPIBT::flow_op_enabled());
        onoff("epibt_straight_op", DPFork::EPIBT::straight_op_enabled());
        // OP2 (LORR_EPIBT_TIEROT): REAL gate — the same EpibtTierot::enabled()
        // the EPIBT op-sort tie-break dispatches on (epibt_tierot.h). Opt-in,
        // default OFF; verify_knobs.py gives it "opt-in" semantics.
        onoff("epibt_tierot", DPFork::EpibtTierot::enabled());
        // OP3 (LORR_EPIBT_OPSA / _TPUT): the op-assignment anneal and its
        // compounding-acceptance swap (epibt_core.h). REAL gates. Opt-in,
        // default OFF; verify_knobs.py gives them "opt-in" semantics.
        onoff("epibt_opsa", DPFork::EPIBT::opsa_enabled());
        onoff("epibt_opsa_tput", DPFork::EPIBT::opsa_tput_enabled());
        onoff("epibt_age", DPFork::EPIBT::age_enabled());
        onoff("epibt_race", DPFork::EpibtRace::enabled());
        onoff("race_mem_log", DPFork::EpibtRace::mem_log_enabled());
        std::cerr << " epibt_race_k=" << DPFork::EpibtRace::race_k();
        onoff("guide_par", DPFork::guide_par_enabled());
        onoff("guide_par_allowed", DPFork::guide_par_allowed(env));
        std::cerr << " guide_ms=" << DPFork::GuideBudget::guide_ms_cap();
        {
            const int guide_share = DPFork::StaticGuide::guide_share();
            std::cerr << " guide_share=";
            if (guide_share < 0) {
                std::cerr << "off";
            } else {
                std::cerr << guide_share;
            }
        }
        std::cerr << " fw_replan_cap=" << DPFork::fw_replan_cap();
        // Stall-triggered LaCAM deadlock rescue valve (rescue_valve.h,
        // LORR_RESCUE). REAL gate; opt-in, default OFF => banner shows off.
        onoff("rescue", DPFork::Rescue::enabled());
        // Cross-map guidance-transfer feature diagnostic (guide_transfer.h,
        // LORR_GUIDE_TRANSFER). REAL gate; opt-in, default OFF.
        onoff("guide_transfer", DPFork::GuideTransfer::enabled());
        // Articulation-point hierarchical decomposition diagnostic
        // (hier_decomp.h, LORR_HIER). REAL gate; opt-in, default OFF.
        onoff("hier", DPFork::Hier::enabled());
        // Space-time junction reservation scheduler (junction_reservation.h,
        // LORR_JUNC_RESERVE). REAL gate; opt-in, default OFF.
        onoff("junc_reserve", DPFork::JuncReserve::enabled());
        onoff("door_detour", DPFork::DoorDetour::enabled());
        onoff("guide_admit", DPFork::GuideAdmission::stuck_enabled());
        onoff("guide_admit_fill", DPFork::GuideAdmission::admit_fill_enabled(
                                   DPFork::StaticGuide::guide_share() >= 0));
        onoff("prog_log", DPFork::GuideAdmission::prog_log_enabled());
        onoff("skip_idle_guide", DPFork::GuideBudget::skip_idle_guide_enabled(
                                    DefaultPlanner::is_large_map(env)));
        onoff("stale_guide_bypass",
              DPFork::GuideBudget::stale_guide_bypass_enabled());
        // ENV INTENT for the room reseed knob (repair-plan §4.6). The REAL
        // gate additionally requires guidance_mode=local, printed on the
        // [MapConfig] banner by planner initialize.
        onoff("portal_reseed", DPFork::portal_reseed_requested());
        // REAL gates again: the same functions epibt_ext.h prepare() uses.
        onoff("epibt_dr", DPFork::EPIBT::Ext::dr_enabled());
        onoff("epibt_jam", DPFork::EPIBT::Ext::jam_enabled());
        // REAL gate (see comment above): the same function planner.cpp's
        // restart-racing block dispatches on.
        onoff("restarts", DPFork::Restarts::enabled());
        onoff("race_tput", DPFork::Restarts::throughput_objective_enabled());
        std::cerr << " race_score=" << DPFork::Restarts::score_mode_name();
        std::cerr << " race_writeback=" << DPFork::RaceWriteback::mode_name();
        onoff("accept_log", DPFork::RaceAcceptLog::enabled());
        onoff("opgen_score_log", DPFork::OpGenDump::score_enabled());
        onoff("route_eff", DPFork::RouteEff::enabled());
        // ERRAND LOOK-THROUGH steer (errand_lookthrough.h,
        // LORR_ERRAND_LOOKTHROUGH). REAL gate; opt-in, default OFF.
        onoff("errand_lt", DPFork::ErrandLookthrough::enabled());
        onoff("flowsum", DPFork::FlowSum::enabled());
        onoff("base_diversity", DPFork::Restarts::base_diversity_enabled());
        // Parallel restart racing (LORR_RESTARTS_PAR, default OFF). REAL gate
        // (the same function planner.cpp's run_restart_racing dispatches on):
        // spreads the K plain best-of-K rollouts across threads. Opt-in
        // semantics in verify_knobs.py. The actual thread count + whether it
        // engaged (par=on requires plain mode + cong off) is logged in
        // [Restarts]/[RestartsPar]; this banner reports the ENV INTENT only.
        onoff("restarts_par", DPFork::Restarts::restarts_par_enabled());
        // Flow-aware destroy-repair refine (LORR_REFINE, default OFF). REAL gate
        // (the same function planner.cpp's run_refine_racing dispatches on):
        // best-of-K neighborhood re-solve over the committed block, no-worse-
        // than-base + no-collision. Firing (run/improved/infeasible) is logged
        // in [Refine]; this banner reports the ENV INTENT only.
        onoff("refine", DPFork::Refine::enabled());
        // AE-1 realized-domain annealing (LORR_ANNEAL_EXEC, the same gate
        // planner.cpp's run_anneal_exec dispatches on): single Metropolis
        // chain over the committed block, acceptance = executor-model replay
        // completions. Firing is logged in [ANNEAL]; ENV INTENT only here.
        onoff("anneal_exec", DPFork::AnnealExec::enabled());
        const auto& a0_probe = DPFork::A0Oracle::probe_config_from_env();
        std::cerr << " a0_probe="
                  << DPFork::A0Oracle::probe_banner_state(a0_probe);
        onoff("a0_sched_quota",
              DPFork::A0Oracle::use_deterministic_scheduler_quota(
                  a0_probe.config,
                  env != nullptr &&
                      (env->map_name.find("room") != std::string::npos ||
                       DPFork::has_room_wall_signature(env))));
        std::cerr << " anneal_eval_horizon="
                  << DPFork::AnnealExec::eval_horizon_mode_name(
                         DPFork::AnnealExec::eval_horizon_mode());
        std::cerr << " anneal_admission="
                  << DPFork::AnnealExec::admission_rank_mode_name(
                         DPFork::AnnealExec::admission_rank_mode());
        // P1 dynamic priority cap (LORR_DYN_FLEET, the same gate planner.cpp
        // and planner_cap.h dispatch on): closest-to-completing active-set
        // selection + parked weight-0 yield. ENV INTENT only here.
        onoff("dyn_fleet", DPFork::DynFleet::enabled());
        {
            // SA acceptance inside restart racing (LORR_SA). REAL
            // three-state gate (sa_override(), the same one planner.cpp's
            // sa_enabled() resolves): the banner reports the ENV OVERRIDE
            // only — "auto" means the per-map MapConfig.sa_anneal default
            // applies in the planner. An unconditional on/off here would
            // lie on sa_anneal maps (effective state is map-dependent);
            // verify_knobs.py checks only explicit on/off overrides.
            const int sa_o = DPFork::Restarts::sa_override();
            std::cerr << " sa="
                      << (sa_o > 0 ? "on" : (sa_o < 0 ? "off" : "auto"));
        }
        // REAL gate (see comment above): the same function the PIBT/EPIBT
        // ranking hooks dispatch on (congestion.h). The map default was
        // applied above, so this is the EFFECTIVE state — verify_knobs.py
        // gives LORR_CONG "map" semantics (the LORR_LANES precedent).
        // LORR_CONG_W is a value knob (like LORR_GUIDE_P), not printed.
        onoff("cong", DPFork::Congestion::enabled());
        // SM2(b) local guidance (LORR_PHI): REAL gate — the same
        // LocalPhi::enabled() the PIBT ranking hook and the planner's
        // build_episode dispatch on (local_phi.h). Map-default capable
        // (random ships it ON); verify_knobs.py gives it "map" semantics.
        // LORR_PHI_W/M/H/KEY/FROZEN are value knobs, not printed.
        onoff("phi", DPFork::LocalPhi::enabled());
        onoff("pibt_regret", DPFork::PibtRegret::enabled());
        onoff("allpairs", DPFork::AllPairs::enabled());
        onoff("btpg_v2", DPFork::BTPG::v2_enabled());
        // TRAFFIC SIGNAL master gate (LORR_TRAFFIC): REAL gate — the same
        // TrafficSignal::enabled() the executor's diagnostic SENSOR
        // (default_executor.cpp PASS S) dispatches on. Opt-in, default OFF;
        // verify_knobs.py gives it "opt-in" semantics. The scheduler/executor
        // congestion-CONTROL knobs were reverted (measured null/refuted — see
        // traffic_signal.h); only the safe sensor + ExcessPressure field remain.
        onoff("traffic", DPFork::TrafficSignal::enabled());
        onoff("anti_osc", DPFork::H0Probe::anti_osc_enabled());
        // REAL gate (see comment above): the same function plan() dispatches
        // on (global_assign.h). Opt-in, default OFF (R3) — verify_knobs.py
        // gives it "opt-in" semantics.
        onoff("global_assign", DPFork::GlobalAssign::enabled());
        // REAL gate (see comment above): the same function plan()'s pickup
        // cost dispatches on (sched_orient.h). Opt-in, default OFF (R3) —
        // verify_knobs.py gives it "opt-in" semantics.
        onoff("sched_orient", DPFork::SchedOrient::enabled());
        onoff("idle_dwell", DPFork::IdleDwell::enabled());
        // Door-wait penalty (room_zones.h, LORR_DOOR_WAIT, R3 default OFF;
        // room-signature pin site). EFFECTIVE state (env override or map pin).
        onoff("door_wait", DPFork::RoomZones::door_wait_enabled());
        // Door-rotation penalty (room_zones.h, LORR_DOOR_ROT, R3 default OFF;
        // room-signature pin site). EFFECTIVE state (env override or map pin).
        onoff("door_rot", DPFork::RoomZones::door_rot_enabled());
        // Production anytime-LNS-over-EPIBT (LORR_LNS): REAL gate used by
        // planner.cpp's dispatch. Map-capable semantics, currently OFF unless
        // an explicit env arm turns it on for A/B.
        onoff("lns", DPFork::Lns::enabled());
        onoff("lns_pushint", DPFork::Lns::pushint_enabled());
        std::cerr << " lns_prio=" << DPFork::Lns::priority_mode_name();
        // 2024 Code-Archive audit scheduler levers (sched_extras.h / the
        // steal-all path in reassignment.h), ALL opt-in default OFF (R3),
        // each printed via the REAL gate (never a duplicated reimplementation
        // — see comments above) so an A/B verifies strictly. cost_shape is on
        // whenever LORR_COST_SHAPE != makespan; percell_cap on for
        // LORR_PERCELL_CAP > 0; mincost_flow / steal_all are on/off env gates.
        // (LORR_COST_K / LORR_PERCELL_CAP are value knobs, not banner-verified
        // — like LORR_CONG_W.)
        onoff("cost_shape", DPFork::SchedExtras::cost_shape_enabled());
        onoff("sched_cong", DPFork::SchedExtras::scheduler_congestion_enabled());
        onoff("narrow", DPFork::SchedExtras::narrow_penalty_enabled());
        onoff("early_finish", DPFork::SchedExtras::early_finish_enabled());
        onoff("task_age", DPFork::SchedExtras::task_age_enabled());
        onoff("percell_cap", DPFork::SchedExtras::percell_cap_enabled());
        onoff("mincost_flow", DPFork::SchedExtras::mincost_flow_enabled());
        onoff("steal_all", Reassignment::steal_all_enabled());
        // GPU multi-source BFS distance backbone (LORR_GPU_DIST, R2 default
        // OFF). REAL gate (never a duplicated reimplementation — see the
        // comments above): the same function gpu_dist.h build_distance_fields()
        // dispatches on. The banner prints the ENV INTENT enabled() (so an
        // on/off A/B verifies strictly via verify_knobs.py opt-in semantics);
        // the separate informational gpu= token reports whether a working
        // device was actually detected (gpu_path_active = enabled && gpu).
        // On the CPU-only build available() is a compile-time false, so gpu=
        // is always off there and the CPU twin always runs (== today).
        onoff("gpu_dist", DPFork::GpuDist::enabled());
        std::cerr << " gpu=" << (DPFork::GpuDist::available() ? "on" : "off");
        // Winner parallel/cooperative + LaCAM-seed refine path
        // (src/dp_fork/winner_gate.h). Printed via the REAL gates plan()
        // dispatches on (enabled / plns_enabled / coop_enabled / async_enabled
        // / lacam_seed_enabled / mw_edge_enabled) so an A/B verifies strictly.
        // Production sets no env -> the whole path is DORMANT and the binary
        // falls back to PIBT; these tokens are the only proof it activated in a
        // scored run, INDEPENDENT of the separate LORR_WLNS_LOG trace gate.
        onoff("wlns", DPFork::WGate::enabled());
        onoff("plns", DPFork::WGate::plns_enabled());
        onoff("coop", DPFork::WGate::coop_enabled());
        onoff("async", DPFork::WGate::async_enabled());
        onoff("wlns_lacam", DPFork::WGate::lacam_seed_enabled());
        // Opt-out (default ON, charged only when MW weights are active): the
        // FW-free static lane edge-penalty in the LNS objective.
        onoff("mw_edge", DPFork::WGate::mw_edge_enabled());
    }
    std::cerr << std::endl;

    // Directed lane fields (LORR_LANES, R3 default OFF): build the per-map
    // weight table + connectivity check + coverage stats at init. Zero-cost
    // no-op while the gate is off; consumers integrate weight() in a later
    // change set (R4: no behaviour change in this one).

    std::cerr << "[Scheduler] Map: " << env->map_name
              << " " << env->rows << "x" << env->cols
              << " walkable=" << walkable
              << " corridor=" << corridor_cells
              << " ratio=" << corridor_ratio
              << " agents=" << env->num_of_agents
              << " → " << (g_use_default_scheduler ? "DEFAULT" : "CUSTOM")
              << std::endl;

    // Step 3: Pre-compute BFS distance tables.
    // get_h(env, src, dst) lazily computes BFS from dst and caches.
    // By calling it for all walkable cells as dst, subsequent calls are O(1).
    // The tables are shared with DefaultPlanner::schedule_plan's full scan,
    // so warming them helps BOTH routing paths. With the evaluation server's
    // 30-min preprocess budget this completes (locally, 30s covers ~5%).
    // Skip for very large maps (>100K walkable) to avoid OOM.
    // Warm-up is all-or-nothing: a full table costs walkable*~48B (htable is
    // an unordered_map), so warming every root needs walkable^2*48B — ~71.7GB
    // on the fulfill map (OOM). Partial scan-order warm-up wastes memory on
    // roots tasks never query, so when full coverage does not fit the budget
    // we stay fully lazy (v3.1.0 semantics). LORR_WARMUP_MB overrides the
    // budget for experiments (unset in evaluation).
    long long warmup_budget_mb = SchedulerPolicy::kDefaultWarmupBudgetMb;
    const char* mb_env = std::getenv("LORR_WARMUP_MB");
    if (mb_env != nullptr) warmup_budget_mb = std::atoll(mb_env);

    if (SchedulerPolicy::warmup_covers_all(walkable, warmup_budget_mb)) {
        DefaultPlanner::init_heuristics(env);

        TimePoint deadline = std::chrono::steady_clock::now()
            + std::chrono::milliseconds(preprocess_time_limit / 3);

        int precomputed = 0;
        for (int loc = 0; loc < total_cells; ++loc) {
            if (env->map[loc] != 0) continue;
            if (std::chrono::steady_clock::now() > deadline) break;
            DefaultPlanner::get_h(env, 0, loc);  // triggers BFS from loc, cached
            precomputed++;
        }
        g_precomputed = (precomputed >= walkable);

        std::cerr << "[Scheduler] Pre-computed BFS: " << precomputed
                  << "/" << walkable << " cells"
                  << (g_precomputed ? " COMPLETE → O(1) lookup" : " PARTIAL")
                  << std::endl;
    } else {
        std::cerr << "[Scheduler] BFS warm-up skipped (full coverage needs >"
                  << warmup_budget_mb << "MB) → lazy tables" << std::endl;
    }

    // P0a: large-map distance oracle (landmarks now; per-goal tables lazily
    // at runtime). Built here too so the SCHEDULER track gets real task
    // pricing even when the organizers replace the planner/executor shims.
    if ((DefaultPlanner::is_large_map(env) ||
         DPFork::GoalBfsPrefetch::enabled() ||
         DPFork::AllPairs::enabled()) &&
        DPFork::DistOracle::enabled()) {
        DPFork::DistOracle::init_full(env);
        std::cerr << "[Scheduler] DistOracle ready: walkable="
                  << env->rows * env->cols << " cells, "
                  << DPFork::DistOracle::alt_k() << " landmarks"
                  << std::endl;
    }
}


void TaskScheduler::plan(int time_limit,
                         std::vector<int>& shared_proposed_schedule)
{
    if (atlas::integration::controller_is_atlas()) {
        atlas::integration::controller_schedule(
            env, time_limit, shared_proposed_schedule);
        return;
    }
    LorrProf::ScopedPhase prof_scheduler(
        LorrProf::Phase::Scheduler,
        env == nullptr ? -1 : env->system_timestep);
    const DPFork::A0Oracle::Config& a0_config =
        DPFork::A0Oracle::probe_config_from_env().config;
    const bool a0_room = env != nullptr &&
        (env->map_name.find("room") != std::string::npos ||
         DPFork::has_room_wall_signature(env));
    const bool a0_scheduler_quota =
        DPFork::A0Oracle::use_deterministic_scheduler_quota(
            a0_config, a0_room);
    std::vector<int> a0_schedule_snapshot =
        a0_scheduler_quota
            ? DPFork::A0Oracle::scheduler_input_snapshot(
                  shared_proposed_schedule, env->curr_task_schedule, true)
            : std::vector<int>();
    std::vector<int>& proposed_schedule =
        a0_scheduler_quota
            ? a0_schedule_snapshot
            : shared_proposed_schedule;
    const A0SchedulePublication a0_schedule_publication{
        a0_scheduler_quota, shared_proposed_schedule, a0_schedule_snapshot};
    // ---- DEFAULT PATH: delegate to default scheduler ----
    if (g_use_default_scheduler) {
        // v3.1.0 budget convention (won the fulfill maps in competition):
        // give the default full scan half the entry budget.
        int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        // The registered prefetch arm supplies ready goal rows. On fulfill,
        // LORR_ALLPAIRS can instead feed the same literal scan from its
        // immutable preprocess matrix. Cold roots NEVER build a dense table
        // on this deadline; a miss falls back to the official get_h path.
        const bool prefetch_enabled = DPFork::GoalBfsPrefetch::enabled();
        const bool allpairs_ready = DPFork::AllPairs::enabled() &&
                                    DPFork::AllPairs::state().ready;
        const DPFork::MapConfig map_config = DPFork::identify_map(env);
        const bool is_fulfill = std::strcmp(map_config.name, "fulfill") == 0;
        if (DPFork::DefaultScanReplica::should_use_exact_consumer(
                g_use_default_scheduler, is_fulfill, prefetch_enabled,
                allpairs_ready)) {
            const auto dense_t0 = std::chrono::steady_clock::now();
            const TimePoint dense_end = dense_t0 +
                                        std::chrono::milliseconds(limit);
            if (!DPFork::DistOracle::st().ready) {
                DPFork::DistOracle::init_full(env);
            }
            static std::unordered_set<int> dense_free_agents;
            static std::unordered_set<int> dense_free_tasks;
            static DPFork::DefaultScanReplica::TailCache dense_tail_cache;
            dense_free_agents.insert(env->new_freeagents.begin(),
                                     env->new_freeagents.end());
            dense_free_tasks.insert(env->new_tasks.begin(),
                                    env->new_tasks.end());
            std::vector<int> agents(dense_free_agents.begin(),
                                    dense_free_agents.end());
            std::vector<int> tasks(dense_free_tasks.begin(),
                                   dense_free_tasks.end());
            // Preserve the official unordered_set iteration order. The two
            // pools receive the same insert/erase sequence as the baseline.
            const std::vector<int> roots =
                DPFork::DefaultScanReplica::collect_distinct_roots(
                    tasks, [&](int task) -> const std::vector<int>& {
                        return env->task_pool.at(task).locations;
                    });
            const std::size_t reserve =
                DPFork::DistOracle::goal_bfs_lru_target_tables(env);
            const bool target_valid =
                roots.size() <= std::numeric_limits<std::size_t>::max() - reserve;
            const std::size_t cache_target =
                target_valid ? roots.size() + reserve : 0;
            const bool working_set_fit = allpairs_ready ||
                (target_valid &&
                 DPFork::DistOracle::admit_goal_table_working_set(cache_target));
            if (prefetch_enabled) {
                DPFork::GoalBfsPrefetch::ensure_started(env);
            }
            if (prefetch_enabled && working_set_fit) {
                for (const int root : roots) {
                    if (!DPFork::DistOracle::goal_table_cached(root)) {
                        DPFork::GoalBfsPrefetch::enqueue_future_errand(root);
                    }
                }
            }
            long long dense_hits = 0;
            long long fallbacks = 0;
            const DPFork::DefaultScanReplica::Result res =
                DPFork::DefaultScanReplica::assign_root_dominance(
                    agents, tasks,
                    [&](int a) { return env->curr_states.at(a).location; },
                    [&](int t) -> const std::vector<int>& {
                        return env->task_pool[t].locations;
                    },
                    [&](int from, int to) -> long long {
                        int distance = -1;
                        if (DPFork::DistOracle::try_ready_exact_distance(
                                env, from, to, distance)) {
                            ++dense_hits;
                            return distance;
                        }
                        ++fallbacks;
                        return DefaultPlanner::get_h(env, from, to);
                    },
                    [&](int from, int to, long long& distance) {
                        int cached_distance = -1;
                        if (!DPFork::DistOracle::try_ready_exact_distance(
                                env, from, to, cached_distance)) {
                            return false;
                        }
                        ++dense_hits;
                        distance = cached_distance;
                        return true;
                    },
                    [&](int root) {
                        return DPFork::DistOracle::ready_exact_goal(root);
                    },
                    [&] {
                        return std::chrono::steady_clock::now() > dense_end;
                    },
                    dense_tail_cache);
            for (const auto& [a, t] : res.assignment) {
                proposed_schedule[a] = t;
                if (t >= 0) {
                    dense_free_agents.erase(a);
                    dense_free_tasks.erase(t);
                }
            }
            const double dense_wall =
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - dense_t0)
                    .count();
            const DPFork::DistOracle::CacheSnapshot cache =
                DPFork::DistOracle::goal_table_cache_snapshot();
            std::cerr << "[DENSE_SCAN] tick=" << env->system_timestep
                      << " source="
                      << (allpairs_ready ? "allpairs" : "prefetch")
                      << " wall_ms=" << dense_wall
                      << " pool_ag=" << agents.size()
                      << " pool_tk=" << tasks.size()
                      << " assigned=" << res.assigned
                      << " dense=" << dense_hits
                      << " fallback=" << fallbacks
                      << " roots=" << roots.size()
                      << " groups=" << res.root_groups
                      << " candidates=" << res.candidate_evaluations
                      << " tail_ready=" << res.tail_ready
                      << " tail_miss=" << res.tail_misses
                      << " mode="
                      << (res.root_dominance_used ? "root" : "literal")
                      << " cache=" << cache.size << "/" << cache.capacity
                      << " fit=" << (working_set_fit ? 1 : 0)
                      << " deadline_hit=" << res.deadline_hit << std::endl;
            return;
        }
        // LORR_SCHED_COLD_LOG (sched_cold_probe.h): read-only, per-window
        // attribution of the default scan's wall time to cold get_h roots vs
        // scan size. The cold test replicates get_h's own miss test via
        // find() ONLY -- operator[] would build the table being counted.
        // Probed BEFORE schedule_plan so "cold" means cold at window start.
        if (DPFork::SchedColdProbe::enabled()) {
            DPFork::SchedColdProbe::RootAccumulator roots;
            auto is_cold = [](int root) {
                const auto it =
                    DefaultPlanner::global_heuristictable.find(root);
                return it == DefaultPlanner::global_heuristictable.end() ||
                       it->second.htable.empty();
            };
            auto add_tasks = [&](const auto& task_ids) {
                for (const int t : task_ids) {
                    const auto tp = env->task_pool.find(t);
                    if (tp == env->task_pool.end()) continue;
                    roots.add(tp->second.locations, is_cold);
                }
            };
            add_tasks(DefaultPlanner::free_tasks);
            add_tasks(env->new_tasks);
            const std::size_t pool_ag = DefaultPlanner::free_agents.size() +
                                        env->new_freeagents.size();
            const std::size_t pool_tk = DefaultPlanner::free_tasks.size() +
                                        env->new_tasks.size();
            const auto probe_t0 = std::chrono::steady_clock::now();
            DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
            const double wall_ms =
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - probe_t0)
                    .count();
            std::cerr << DPFork::SchedColdProbe::format_line(
                             env->system_timestep, pool_ag, pool_tk,
                             DefaultPlanner::free_agents.size(), wall_ms,
                             roots.stats())
                      << std::endl;
            return;
        }
        DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
        return;
    }

    // ---- CUSTOM PATH: batch + short-task priority ----
    // Budget-confounder fix: the global-assign arm must get the SAME budget
    // tier as the DEFAULT path it is being compared against (time_limit/2),
    // not the custom path's smaller compute_scheduler_budget_ms tier (/4 on
    // mid-size maps). Without this, an A/B between global-assign-on (CUSTOM)
    // and the default routing (DEFAULT, /2) would confound the assignment
    // quality with a halved scheduler budget — the cheaper budget could mask
    // or fake the L5 win. So when LORR_GLOBAL_ASSIGN is on we give the custom
    // path the v3.1.0 /2 convention the default delegation uses above.
    long long budget_ms =
        (DPFork::GlobalAssign::enabled() ||
         DPFork::SchedExtras::mincost_flow_enabled() ||
         DPFork::SchedExtras::early_finish_enabled() ||
         DPFork::SchedExtras::task_age_enabled() ||
         DPFork::SchedOrient::enabled() ||
         g_corridor_custom_probe_active)
            ? std::max(5, time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE)
            : compute_scheduler_budget_ms(time_limit, env->rows * env->cols);
    TimePoint endtime = a0_scheduler_quota
        ? TimePoint::max()
        : std::chrono::steady_clock::now() +
              std::chrono::milliseconds(budget_ms);

    update_frozen_episodes(env);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());
    const int sched_pruned_cap =
        DPFork::CapQueue::prune_static_capped_free_agents(
            free_agents, g_agent_cap,
            // DYN_FLEET skips the static id-prune: assignments flow to the
            // whole fleet (parked agents' unopened tasks stay stealable via
            // the existing ATPP path); parking is the planner's job.
            g_dyn_cap || DPFork::DynFleet::enabled());
    // LORR_DYN_CAP: recompute the parked working-set by NEED (nearest free task)
    // before any assignment consults is_capped(). Env-gated default-OFF so the
    // O(free_agents x free_tasks) get_h pass is prod-inert; meant for room-scale
    // A/B, not the 10k maps.
    if (g_dyn_cap && g_agent_cap > 0) {
        const int n = env->num_of_agents;
        std::vector<int> pickups;
        pickups.reserve(free_tasks.size());
        for (int t : free_tasks) {
            auto tp = env->task_pool.find(t);
            if (tp != env->task_pool.end() && !tp->second.locations.empty())
                pickups.push_back(tp->second.locations.front());
        }
        std::vector<long long> dist(n, INT64_MAX);
        std::vector<char> working(n, 0);
        for (int i = 0; i < n; ++i) {
            if (i < static_cast<int>(env->curr_task_schedule.size()) &&
                env->curr_task_schedule[i] >= 0) { working[i] = 1; continue; }
            const int aloc = env->curr_states.at(i).location;
            long long best = INT64_MAX;
            for (int p : pickups) {
                const long long hh = DefaultPlanner::get_h(env, aloc, p);
                if (hh < best) best = hh;
            }
            dist[i] = best;
        }
        g_capped = DPFork::DynCap::select_capped(n, g_agent_cap, dist, working);
    }
    apply_early_finish_reservations(env, proposed_schedule);

    // Env-gated scheduler ramp diagnostic (prod-inert; LORR_SCHED_LOG=on).
    // Resolves the iron ramp question: why only ~2 agents/call are assigned
    // despite a large free pool (free_ag/free_tk are the pools the assignment
    // sees; assigned = how many it actually placed this call). One line per
    // replan window; never emitted unless the env knob is set.
    const std::size_t sched_in_ag = free_agents.size();
    const std::size_t sched_in_tk = free_tasks.size();
    const std::size_t sched_new_ag = env->new_freeagents.size();
    const std::size_t sched_new_tk = env->new_tasks.size();
    auto sched_log = [&](const char* path) {
        static const bool on = [] {
            const char* p = std::getenv("LORR_SCHED_LOG");
            return p != nullptr &&
                   (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
        }();
        if (!on) return;
        std::cerr << "[SCHEDLOG] tick="
                  << (env != nullptr ? env->system_timestep : -1)
                  << " new_ag=" << sched_new_ag << " new_tk=" << sched_new_tk
                  << " free_ag=" << sched_in_ag << " free_tk=" << sched_in_tk
                  << " pruned_cap=" << sched_pruned_cap
                  << " assigned="
                  << (sched_in_ag >= free_agents.size()
                          ? sched_in_ag - free_agents.size() : 0)
                  << " cap=" << g_agent_cap << " path=" << path << std::endl;
    };
    auto digest_schedule = [&] {
        std::vector<std::vector<std::uint64_t>> rows;
        rows.reserve(proposed_schedule.size());
        for (std::size_t agent = 0; agent < proposed_schedule.size(); ++agent) {
            rows.push_back({agent, static_cast<std::uint64_t>(
                                       proposed_schedule[agent])});
        }
        return DPFork::A0Oracle::digest_sorted_rows(rows);
    };
    auto digest_free_sets = [&] {
        std::vector<std::vector<std::uint64_t>> rows;
        rows.reserve(free_agents.size() + free_tasks.size());
        for (int agent : free_agents) {
            rows.push_back({0, static_cast<std::uint64_t>(agent)});
        }
        for (int task : free_tasks) {
            rows.push_back({1, static_cast<std::uint64_t>(task)});
        }
        return DPFork::A0Oracle::digest_sorted_rows(rows);
    };
    auto digest_assignments = [&] {
        std::vector<std::vector<std::uint64_t>> rows;
        rows.reserve(g_assign_meta.size());
        for (const auto& [agent, meta] : g_assign_meta) {
            rows.push_back({static_cast<std::uint64_t>(agent),
                            static_cast<std::uint64_t>(meta.task),
                            static_cast<std::uint64_t>(meta.t_assign),
                            static_cast<std::uint64_t>(meta.h0)});
        }
        return DPFork::A0Oracle::digest_sorted_rows(rows);
    };
    const std::uint64_t a0_sched_entry_schedule = digest_schedule();
    const std::uint64_t a0_sched_entry_free = digest_free_sets();
    const std::uint64_t a0_sched_entry_meta = digest_assignments();
    auto a0_sched_log = [&](const char* path) {
        if (!a0_scheduler_quota || env->system_timestep % 10 != 0 ||
            env->system_timestep < a0_config.target_timestep) {
            return;
        }
        std::fprintf(
            stderr,
            "[A0_SCHED] tick=%d curr=%d path=%s "
            "entry_schedule=%016llx entry_free=%016llx entry_meta=%016llx "
            "exit_schedule=%016llx exit_free=%016llx exit_meta=%016llx\n",
            env->system_timestep, env->curr_timestep, path,
            static_cast<unsigned long long>(a0_sched_entry_schedule),
            static_cast<unsigned long long>(a0_sched_entry_free),
            static_cast<unsigned long long>(a0_sched_entry_meta),
            static_cast<unsigned long long>(digest_schedule()),
            static_cast<unsigned long long>(digest_free_sets()),
            static_cast<unsigned long long>(digest_assignments()));
    };

    // The guide-safe sparse arm owns the full scheduler slice. Running it here,
    // before the O(agents*tasks) legacy greedy, prevents the legacy scan from
    // consuming the deadline and making rematch permanently inert.
    if (try_preopen_batch_plan(env, proposed_schedule, endtime)) {
        sched_log("preopen_batch");
        reserve_early_finish_tasks(env, endtime);
        record_assignments(env, proposed_schedule);
        a0_sched_log("preopen_batch");
        return;
    }

    if (free_agents.empty() || free_tasks.empty()) {
        sched_log("empty");
        reserve_early_finish_tasks(env, endtime);
        record_assignments(env, proposed_schedule);
        refine_assignments(env, proposed_schedule, endtime);
        a0_sched_log("empty");
        return;
    }

    // ANONYMOUS MIN-COST FLOW (LORR_MINCOST_FLOW): when on it REPLACES
    // heap-greedy — match agents to pickup CELLS anonymously (Hungarian over
    // the agent x distinct-cell exact-distance matrix, or an auction/greedy
    // above the size threshold), then bind each cell to its cheapest unused
    // task. Checked FIRST so it wins when both gates are on. The free sets are
    // mutated in place (assigned agents/tasks erased), so the record/refine
    // tail runs identically to the other custom paths.
    if (DPFork::SchedExtras::mincost_flow_enabled()) {
        DPFork::SchedExtras::assign(env, proposed_schedule, free_agents,
                                    free_tasks, endtime);
        sched_log("mincost");
        reserve_early_finish_tasks(env, endtime);
        record_assignments(env, proposed_schedule);
        refine_assignments(env, proposed_schedule, endtime);
        a0_sched_log("mincost");
        return;
    }

    // Heap-greedy global assignment (LORR_GLOBAL_ASSIGN): pop the globally
    // cheapest (agent,task) edge, assign iff both still free — recovers ~70%
    // of the arbitrary-order regret the L5 bench measured (8.8-11.2% vs
    // Hungarian). REPLACES the TOP_K=16 prefilter routine below. COST-SHAPE
    // (LORR_COST_SHAPE) and PER-CELL CAP (LORR_PERCELL_CAP) compose inside
    // GlobalAssign::assign (both default no-ops). The free sets are mutated in
    // place (assigned agents/tasks erased), so the record/refine tail runs
    // identically to the other custom paths.
    if (DPFork::GlobalAssign::enabled()) {
        DPFork::GlobalAssign::assign(env, proposed_schedule, free_agents,
                                     free_tasks, endtime);
        sched_log("global");
        reserve_early_finish_tasks(env, endtime);
        record_assignments(env, proposed_schedule);
        refine_assignments(env, proposed_schedule, endtime);
        a0_sched_log("global");
        return;
    }

    int cols = env->cols;

    // Snapshot free tasks
    std::vector<int> task_ids(free_tasks.begin(), free_tasks.end());
    if (a0_scheduler_quota) {
        task_ids = DPFork::A0Oracle::deterministic_id_order(task_ids);
    }
    int n_tasks = static_cast<int>(task_ids.size());

    std::vector<int> task_first_loc(n_tasks);
    std::vector<int> task_internal_cost(n_tasks);
    // Hoisted: exact_enabled() is cheap (no getenv) but this is a per-errand-leg
    // inner loop and the answer cannot change inside one scheduler call.
    const bool ct_exact = DPFork::ChainTail::exact_enabled();
    for (int j = 0; j < n_tasks; ++j) {
        const auto& t = env->task_pool[task_ids[j]];
        task_first_loc[j] = t.locations.empty() ? 0 : t.locations[0];
        int icost = 0;
        for (size_t w = 1; w < t.locations.size(); ++w) {
            // True BFS distance once tables are complete (O(1) lookups);
            // Manhattan only as the cold fallback — a cold get_h here would
            // trigger a full-component BFS per errand pair.
            // LORR_CHAIN_TAIL_EXACT: price the tail exactly even when the BFS
            // warm-up was skipped. The probe measured that this moves the argmin
            // on 44.2% of orz assignments; whether it moves THROUGHPUT is what
            // the A/B decides.
            icost += (g_precomputed || ct_exact)
                         ? fast_dist(env, t.locations[w-1], t.locations[w])
                         : manhattan(t.locations[w-1], t.locations[w], cols);
        }
        task_internal_cost[j] = icost;
    }
    // [CHAIN_TAIL] The ORACLE leg, priced beside the shipped cheap leg. This is
    // the whole counterfactual, and it is well-posed only because the two legs
    // are genuinely DIFFERENT functions here -- verified on the box: orz prints
    // unsealed=1 (walkable 96,603 <= the exact-table limit) so fast_dist routes
    // to ALT, while the tail above falls to manhattan() because the run prints
    // "warm-up skipped (full coverage needs >2048MB)" and g_precomputed stays
    // false for the whole run. If fast_dist ever degraded to get_h/Manhattan
    // here, both arms would collapse onto one function, every argmin would
    // trivially agree, and the probe would report a FALSE KILL of the kernel.
    // task_internal_cost is the SINGLE shared input to both the batch argmin
    // (free_agents>100, the live path on orz) and the normal one, so pricing the
    // oracle leg once here covers both decision sites.
    std::vector<long long> task_tail_oracle;
    const bool ct_on = DPFork::ChainTail::enabled();
    if (ct_on) {
        task_tail_oracle.assign(n_tasks, 0);
        for (int j = 0; j < n_tasks; ++j) {
            const auto& t = env->task_pool[task_ids[j]];
            long long o = 0;
            for (size_t w = 1; w < t.locations.size(); ++w)
                o += fast_dist(env, t.locations[w-1], t.locations[w]);
            task_tail_oracle[j] = o;
        }
    }
    const DPFork::SchedExtras::PickupPressure pickup_pressure =
        DPFork::SchedExtras::scheduler_congestion_enabled()
            ? DPFork::SchedExtras::make_pickup_pressure(env, 1)
            : DPFork::SchedExtras::PickupPressure();
    auto pickup_bias_cost = [&](int task_idx) -> long long {
        return DPFork::SchedExtras::assignment_pickup_bias(
            env, pickup_pressure, task_first_loc[task_idx]);
    };

    std::vector<bool> assigned(n_tasks, false);

    // Rotation-aware pickup cost (LORR_SCHED_ORIENT): read the gate ONCE
    // here, not per candidate (the global_assign budget-tier precedent —
    // a getenv in the inner loop would be O(agents*TOP_K)). When on, the
    // agent→pickup term is OrientH's exact move+rotation cost from the
    // agent's CURRENT orientation; it falls back to fast_dist whenever the
    // table is unavailable (returns -1).
    const bool so_on = DPFork::SchedOrient::enabled();

    // ---- FAST PATH: Batch assignment when many agents are free ----
    bool use_batch = (free_agents.size() > 100);

    if (use_batch) {
        struct AgentLoc { int id; int loc; int dir; };
        std::vector<AgentLoc> agents_vec;
        agents_vec.reserve(free_agents.size());
        for (int aid : free_agents) {
            const auto& s = env->curr_states.at(aid);
            agents_vec.push_back({aid, s.location, s.orientation});
        }
        if (a0_scheduler_quota) {
            std::sort(agents_vec.begin(), agents_vec.end(),
                      [](const AgentLoc& left, const AgentLoc& right) {
                          return left.id < right.id;
                      });
        }

        for (auto& ag : agents_vec) {
            // Deadline check per agent: each iteration costs O(T) Manhattan
            // plus up to TOP_K get_h lookups, and a cold get_h can expand a
            // full-component BFS (~ms each). Overrunning here steals
            // wall-clock directly from the path planner's flow budget.
            if (std::chrono::steady_clock::now() > endtime) break;

            // Never park a fresh task on a long-frozen agent: leave it in
            // the queue for a mobile agent; this agent retries once its
            // freeze streak resets.
            if (sched_long_frozen(ag.id)) {
                SolverStats::inc(SolverStats::kSchedFrozenSkips);
                continue;
            }
            if (is_capped(ag.id)) continue;

            struct Cand { int idx; int md; };
            std::vector<Cand> cands;
            cands.reserve(n_tasks);
            for (int j = 0; j < n_tasks; ++j) {
                if (assigned[j]) continue;
                cands.push_back({j, manhattan(ag.loc, task_first_loc[j], cols)});
            }
            if (cands.empty()) continue;

            int k = std::min(TOP_K, static_cast<int>(cands.size()));
            std::partial_sort(cands.begin(), cands.begin() + k, cands.end(),
                [](const Cand& a, const Cand& b) { return a.md < b.md; });

            int best_idx = -1;
            long long best_cost = INT_MAX;
            std::vector<DPFork::ChainTail::CandidateCost> ct_cands;
            if (ct_on) ct_cands.reserve(static_cast<std::size_t>(k));
            for (int ci = 0; ci < k; ++ci) {
                if (std::chrono::steady_clock::now() > endtime) break;
                int tidx = cands[ci].idx;
                const auto& task = env->task_pool[task_ids[tidx]];
                // Pickup leg: OrientH move+rotation cost from the agent's
                // current facing when LORR_SCHED_ORIENT is on and a table
                // exists, else the O(1)-after-preprocessing grid distance.
                int pickup_dist = so_on ? DPFork::SchedOrient::pickup_cost(
                                              env, ag.loc, ag.dir,
                                              task.locations[0])
                                        : -1;
                if (pickup_dist < 0)
                    pickup_dist = fast_dist(env, ag.loc, task.locations[0]);
                long long cost = apply_task_age(
                    env, task,
                    pickup_dist + task_internal_cost[tidx] +
                        pickup_bias_cost(tidx));
                if (cost < best_cost) {
                    best_cost = cost;
                    best_idx = tidx;
                }
                // [CHAIN_TAIL] mirror this candidate under BOTH currencies.
                // invariant = everything the tail repricing does NOT touch.
                if (ct_on) {
                    DPFork::ChainTail::CandidateCost cc;
                    cc.task_id = task_ids[tidx];
                    cc.invariant = pickup_dist + pickup_bias_cost(tidx);
                    cc.tail_cheap = task_internal_cost[tidx];
                    cc.tail_oracle = task_tail_oracle[tidx];
                    cc.discount = (pickup_dist + task_internal_cost[tidx] +
                                   pickup_bias_cost(tidx)) - cost;
                    ct_cands.push_back(cc);
                }
            }

            if (ct_on && !ct_cands.empty()) {
                const DPFork::ChainTail::Verdict v =
                    DPFork::ChainTail::evaluate(ct_cands.data(), ct_cands.size());
                ct_summary().observe(v, DPFork::ChainTail::Site::kBatch,
                                     best_idx >= 0 ? task_ids[best_idx] : -1);
                ct_summary().note_site_decision(DPFork::ChainTail::Site::kBatch);
            }

            if (best_idx >= 0) {
                proposed_schedule[ag.id] = task_ids[best_idx];
                assigned[best_idx] = true;
            }
        }

        for (auto& ag : agents_vec) {
            if (proposed_schedule[ag.id] != -1) {
                free_agents.erase(ag.id);
                free_tasks.erase(proposed_schedule[ag.id]);
            }
        }
        sched_log("batch");
        if (ct_on) DPFork::ChainTail::emit_summary(ct_summary(), "orz/batch");
        reserve_early_finish_tasks(env, endtime);
        record_assignments(env, proposed_schedule);
        refine_assignments(env, proposed_schedule, endtime);
        a0_sched_log("batch");
        return;
    }

    // ---- NORMAL PATH: Per-agent with timeout ----
    std::vector<int> deterministic_agents;
    if (a0_scheduler_quota) {
        deterministic_agents.assign(free_agents.begin(), free_agents.end());
        deterministic_agents = DPFork::A0Oracle::deterministic_id_order(
            deterministic_agents);
    }
    std::size_t deterministic_agent_index = 0;
    auto it = free_agents.begin();
    while (a0_scheduler_quota
               ? deterministic_agent_index < deterministic_agents.size()
               : it != free_agents.end()) {
        if (std::chrono::steady_clock::now() > endtime) break;

        const int agent_id = a0_scheduler_quota
            ? deterministic_agents[deterministic_agent_index]
            : *it;

        // I2 also applies on the normal path (the batch path covers only
        // the >100-free burst; steady-state assignment flows through here
        // and was previously NOT frozen-aware — measured skips were 0).
        if (sched_long_frozen(agent_id)) {
            SolverStats::inc(SolverStats::kSchedFrozenSkips);
            if (a0_scheduler_quota) {
                ++deterministic_agent_index;
            } else {
                ++it;
            }
            continue;
        }
        if (is_capped(agent_id)) {
            if (a0_scheduler_quota) {
                ++deterministic_agent_index;
            } else {
                ++it;
            }
            continue;
        }

        int agent_loc = env->curr_states.at(agent_id).location;
        int agent_dir = env->curr_states.at(agent_id).orientation;

        struct Candidate { int idx; int man_dist; };
        std::vector<Candidate> candidates;
        candidates.reserve(n_tasks);

        for (int j = 0; j < n_tasks; ++j) {
            if (assigned[j]) continue;
            candidates.push_back({j, manhattan(agent_loc, task_first_loc[j], cols)});
        }

        if (candidates.empty()) {
            proposed_schedule[agent_id] = -1;
            if (a0_scheduler_quota) {
                ++deterministic_agent_index;
            } else {
                ++it;
            }
            continue;
        }

        int k = std::min(TOP_K, static_cast<int>(candidates.size()));
        std::partial_sort(candidates.begin(), candidates.begin() + k, candidates.end(),
            [](const Candidate& a, const Candidate& b) { return a.man_dist < b.man_dist; });

        int best_task_idx = -1;
        long long best_cost = INT_MAX;
        std::vector<DPFork::ChainTail::CandidateCost> ct_cands;
        if (ct_on) ct_cands.reserve(static_cast<std::size_t>(k));

        for (int ci = 0; ci < k; ++ci) {
            if (std::chrono::steady_clock::now() > endtime) break;
            int task_idx = candidates[ci].idx;
            int task_id = task_ids[task_idx];
            const auto& task = env->task_pool[task_id];

            // Pickup leg: OrientH move+rotation cost from the agent's
            // current facing when LORR_SCHED_ORIENT is on and a table
            // exists, else the O(1)-after-preprocessing grid distance.
            int pickup_dist = so_on ? DPFork::SchedOrient::pickup_cost(
                                          env, agent_loc, agent_dir,
                                          task.locations[0])
                                    : -1;
            if (pickup_dist < 0)
                pickup_dist = fast_dist(env, agent_loc, task.locations[0]);
            long long cost = apply_task_age(
                env, task,
                pickup_dist + task_internal_cost[task_idx] +
                    pickup_bias_cost(task_idx));

            if (cost < best_cost) {
                best_cost = cost;
                best_task_idx = task_idx;
            }
            // [CHAIN_TAIL] same mirror as the batch site.
            if (ct_on) {
                DPFork::ChainTail::CandidateCost cc;
                cc.task_id = task_id;
                cc.invariant = pickup_dist + pickup_bias_cost(task_idx);
                cc.tail_cheap = task_internal_cost[task_idx];
                cc.tail_oracle = task_tail_oracle[task_idx];
                cc.discount = (pickup_dist + task_internal_cost[task_idx] +
                               pickup_bias_cost(task_idx)) - cost;
                ct_cands.push_back(cc);
            }
        }

        if (ct_on && !ct_cands.empty()) {
            const DPFork::ChainTail::Verdict v =
                DPFork::ChainTail::evaluate(ct_cands.data(), ct_cands.size());
            ct_summary().observe(v, DPFork::ChainTail::Site::kNormal,
                                 best_task_idx >= 0 ? task_ids[best_task_idx] : -1);
            ct_summary().note_site_decision(DPFork::ChainTail::Site::kNormal);
        }

        // [SCHED_RECALL] Does the Manhattan TOP_K=16 prefilter miss the task an
        // exact scan would pick? candidates[] is ALREADY Manhattan-ranked here
        // (the partial_sort above), so scoring it in that order with the SHIPPED
        // cost function is exactly the prefilter's own ranking -- recall@K then
        // falls straight out. Cost is the probe's alone: it scores the FULL set,
        // which production deliberately does not, so it stays default-OFF.
        if (DPFork::SchedRecall::enabled() && !candidates.empty()) {
            const auto t0 = std::chrono::steady_clock::now();
            static const std::vector<int> ks = {16, 48};
            const int n_c = static_cast<int>(candidates.size());
            auto exact = [&](int i) -> long long {
                const int ti = candidates[static_cast<std::size_t>(i)].idx;
                const auto& tk = env->task_pool[task_ids[ti]];
                int pd = so_on ? DPFork::SchedOrient::pickup_cost(
                                     env, agent_loc, agent_dir, tk.locations[0])
                               : -1;
                if (pd < 0) pd = fast_dist(env, agent_loc, tk.locations[0]);
                return apply_task_age(env, tk,
                    pd + task_internal_cost[ti] + pickup_bias_cost(ti));
            };
            const auto r = DPFork::SchedRecall::evaluate_decision(n_c, ks, exact);
            DPFork::SchedRecall::acc_add(DPFork::SchedRecall::global_acc(), r);
            DPFork::SchedRecall::acc_add_nanos(
                DPFork::SchedRecall::global_acc(),
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now() - t0).count());
        }

        if (best_task_idx >= 0) {
            proposed_schedule[agent_id] = task_ids[best_task_idx];
            assigned[best_task_idx] = true;
            free_tasks.erase(task_ids[best_task_idx]);
            if (a0_scheduler_quota) {
                free_agents.erase(agent_id);
                ++deterministic_agent_index;
            } else {
                it = free_agents.erase(it);
            }
        } else {
            proposed_schedule[agent_id] = -1;
            if (a0_scheduler_quota) {
                ++deterministic_agent_index;
            } else {
                ++it;
            }
        }
    }

    sched_log("normal");
    if (ct_on) DPFork::ChainTail::emit_summary(ct_summary(), "sched/normal");
    if (DPFork::SchedRecall::enabled()) DPFork::SchedRecall::emit_summary(std::cerr);
    reserve_early_finish_tasks(env, endtime);
    record_assignments(env, proposed_schedule);
    refine_assignments(env, proposed_schedule, endtime);
    a0_sched_log("normal");
}
