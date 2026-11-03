// FORK of default_planner/flow.cpp (utils/fork_tfog.py) — namespace TFOG, ours to modify.


#include "tfog_flow.h"


#include <random>
#include <unordered_set>
#include <deque>
#include <cstdio>
#include <cstdlib>
#include <omp.h>
#include <algorithm>

namespace TFOG{

std::mt19937 g(0);


//remove flow for each location's outgoing edge according to the traj
void remove_traj(TrajLNS& lns, int agent){
    lns.soc -= lns.trajs[agent].size() - 1;
    if (lns.trajs[agent].size() <= 1){
        return;
    }
    int loc, prev_loc, diff, d, to;

    to = lns.trajs[agent].size();

    for (int j = 1; j < to; j++){
        loc = lns.trajs[agent][j];
        prev_loc = lns.trajs[agent][j-1];
        diff = loc - prev_loc;
        d = get_d(diff, lns.env);


        lns.flow[prev_loc].d[d] -= 1;

    }
}

void add_traj(TrajLNS& lns, int agent){

    //update last replan time for agent
    lns.fw_metrics[agent].last_replan_t = lns.env->curr_timestep;

    lns.soc += lns.trajs[agent].size() - 1;
    if (lns.trajs[agent].size() <= 1){
        return;
    }
    int loc, prev_loc, diff, d;
    for (int j = 1; j < lns.trajs[agent].size(); j++){
        loc = lns.trajs[agent][j];
        prev_loc = lns.trajs[agent][j-1];
        diff = loc - prev_loc;
        d = get_d(diff, lns.env);

        lns.flow[prev_loc].d[d] += 1;

    }
}


void get_deviation(TrajLNS& lns){
    lns.deviation_agents.clear();
    for  (int i=0; i< lns.env->num_of_agents;i++){
        if (lns.traj_dists[i].empty() || lns.trajs[i].empty())
            continue;

        std::pair<int,int> dists =  get_source_2_path(lns.traj_dists[i], lns.env, lns.env->curr_states[i].location, &(lns.neighbors));

        if (dists.first > 0){
            lns.deviation_agents.emplace_back(dists.first, i);
        }
    }

    std::sort(lns.deviation_agents.begin(), lns.deviation_agents.end(),
        [](std::pair<int,int>& a, std::pair<int,int>& b)
		{
            return a.first > b.first;
        });
    return;
}

void update_fw_metrics(TrajLNS& lns){
    for  (int i=0; i< lns.env->num_of_agents;i++){
        lns.fw_metrics[i].id = i;
        lns.fw_metrics[i].rand = rand();
        lns.fw_metrics[i].deviation = 0;
        if (lns.traj_dists[i].empty() || lns.trajs[i].empty())
            continue;
        std::pair<int,int> dists =  get_source_2_path(lns.traj_dists[i], lns.env, lns.env->curr_states[i].location, &(lns.neighbors));
        assert(dists.first >= 0 );
        lns.fw_metrics[i].deviation = dists.first;
    }
    return;
}


// E55 flow-phase profiler (LORR_TFOG_PROF=1): split serial vs parallel work.
// g_prof_boot_* are written by the bootstrap loop in tfog_planner.cpp.
long long g_prof_boot_us = 0, g_prof_boot_replans = 0;
static long long g_prof_fwm_us = 0, g_prof_loop_us = 0;
// E55b: split the loop into the parallel astar region vs the serial
// remove/commit, and track batch-fill efficiency (goal-dedup waste).
static long long g_prof_astar_us = 0, g_prof_commit_us = 0;
static long long g_prof_batches = 0, g_prof_batch_agents = 0;
static int g_prof = []{ const char* v = getenv("LORR_TFOG_PROF"); return v ? atoi(v) : 0; }();

// v7.1: LORR_TFOG_THREADS=K batches K independent A* replans per step —
// searches read flow RO (goals deduped: per-goal heuristic tables expand
// lazily inside astar), all flow edits stay sequential. Batched replan with
// intra-batch-stale flow is the standard delayed-update relaxation. Shared
// by frank_wolfe and the init bootstrap (E55b).
int tfog_nthreads() {
    static int nthreads = []{ const char* v = getenv("LORR_TFOG_THREADS");
                              if (v) return atoi(v);
                              // default: hardware minus headroom — 30 on
                              // the solo 32-vCPU eval box; respects
                              // OMP_NUM_THREADS on the shared farm (=4
                              // under the share policy). Outcomes
                              // validated at 4t, dose at 8t; >8t is the
                              // eval baseline's job to measure.
                              return std::max(4, omp_get_max_threads() - 2); }();
    return nthreads;
}
static std::deque<MemoryPool>& tfog_pools(size_t map_size) {
    static std::deque<MemoryPool> pools;
    while ((int)pools.size() < tfog_nthreads()) {
        pools.emplace_back();
        pools.back().init(map_size);
    }
    return pools;
}

// E57: the batched-parallel relaxation plans each batch against a FROZEN flow
// snapshot — agents within a batch don't see each other's flow contributions.
// On a large fleet this is amortized (many batches/round, and the raw
// throughput win dominates); on a small/dense fleet it DESTROYS the sequential
// flow coordination those maps live on. Farm A/B (lifelong_v7diag, E57):
//   room_200: sealed 403, THREADS=1 412 (==sealed), THREADS>=2 276  (-32%)
//   maze_40 : sealed 469, THREADS=4 434  (-7.5%)
// The collapse is at THREADS>=2 (ANY batch), NOT at high thread counts — it is
// the relaxation, not the core count. So gate the parallel path on fleet size:
// below the threshold fall back to sequential FW (byte-identical to sealed).
// Default 1800: gates the maps the v7-boot EVAL proved collapsed by batching —
// rand-A (1500a, score 0.563, batch=240/1500=16%=the collapse fraction), room
// (200a, 0.354/0.377), maze (50a, 0.535) → sequential = sealed quality. Leaves
// bos (2000a, 0.877 ✓) and orz/fulfill (>=4000) PARALLEL: bos is a 65k-cell map
// where 2000 sequential A* may not fit the budget (needs the throughput) and it
// already scores well, so don't touch it; orz keeps its +147% cap win. So 1800
// sits cleanly between rand (1500) and bos (2000). LORR_TFOG_PARMIN overrides.
static int tfog_par_min() {
    static int m = []{ const char* v = getenv("LORR_TFOG_PARMIN");
                       return v ? atoi(v) : 1800; }();
    return m;
}
// Effective FW thread count given the live fleet size (1 = sequential).
static int tfog_eff_threads(int num_agents) {
    return num_agents >= tfog_par_min() ? tfog_nthreads() : 1;
}
// Batch size = how many agents share one frozen-flow snapshot (the staleness
// dose). Defaults to nthreads*8 (couples staleness to core count), but
// LORR_TFOG_BMAX decouples it: e.g. BMAX=240 reproduces the eval box's
// THREADS=30 path quality on a 4-core farm sim (the batch just runs 4-wide,
// same paths, slower wall-clock). E57 calibration knob.
// Baked per-map ceiling on bmax (set at preprocess via tfog_set_bmax_cap, e.g.
// orz). 0 = no cap. The explicit LORR_TFOG_BMAX env wins outright (farm A/B);
// without it, bmax = min(nthreads*8, g_bmax_cap). The default *8 couples the
// staleness dose to core count, so the 30-thread eval box gets bmax=240 while
// the <=8-thread farm gets <=64 — meaning the farm never reproduces the
// over-batch the eval box suffers. Capping at the farm-validated dose decouples
// them: the farm (where nthreads*8 <= cap) is unchanged, only the eval box is
// held back. See project_orz_farm_overscore / project_fw_batch_staleness.
static int g_bmax_cap = 0;
void tfog_set_bmax_cap(int cap) { g_bmax_cap = cap; }
static int tfog_bmax(int nthreads) {
    static int b = []{ const char* v = getenv("LORR_TFOG_BMAX");
                       return v ? atoi(v) : 0; }();
    if (b > 0) return b;                          // explicit env override
    int n = nthreads * 8;
    if (g_bmax_cap > 0 && n > g_bmax_cap) n = g_bmax_cap;
    return n;
}
// E58: remove-self-only relaxation. When ON, the parallel batch does NOT remove
// the whole batch from the flow up front; instead each agent's A* reads the flow
// minus ONLY its own old path (subtract_self), so every other agent's path stays
// visible — corridors never look empty. This is the correct fix for the batched
// staleness (E57): it decouples bmax (pure MT-throughput knob) from coordination
// quality, so we can keep large batches AND avoid the small-map collapse.
// LORR_TFOG_KEEPOTHERS=1 enables. Default 0 = legacy remove-whole-batch.
static int tfog_keep_others() {
    static int k = []{ const char* v = getenv("LORR_TFOG_KEEPOTHERS");
                       return v ? atoi(v) : 0; }();
    return k;
}

// E55b: batched-parallel replan of `agents` (each replanned exactly once),
// reusing the frank_wolfe relaxation. Unlike frank_wolfe this processes a
// FIXED set (the init bootstrap's goal-changed agents) and must handle
// empty trajs (brand-new agents needing an initial path). Profiling showed
// this loop was the dominant Amdahl serializer: fulfill 46% serial, 859k
// serial replans. Stops at the deadline like the old serial loop. Returns
// the number of successful replans.
long long batch_bootstrap(TrajLNS& lns, const std::vector<int>& agents, TimePoint deadline) {
    const int nthreads = tfog_eff_threads(lns.env->num_of_agents);
    long long done = 0;
    if (nthreads <= 1) {
        // sequential fallback mirrors the original loop semantics
        for (int ag : agents) {
            if (std::chrono::steady_clock::now() > deadline) break;
            std::vector<int> old_traj = lns.trajs[ag];
            if (!lns.trajs[ag].empty()) remove_traj(lns, ag);
            if (!update_traj(lns, ag, &deadline)) {
                lns.trajs[ag] = old_traj;
                if (!old_traj.empty()) add_traj(lns, ag);
                break;
            }
            done++;
        }
        return done;
    }
    const bool keep = tfog_keep_others();
    auto& pools = tfog_pools(lns.env->map.size());
    const int bmax = tfog_bmax(nthreads);
    // Process every agent exactly once. Same-goal agents are DEFERRED to a
    // later batch, never dropped: per-goal heuristic tables expand lazily in
    // astar so two same-goal searches can't share a parallel batch, but every
    // goal-changed agent must still get a guide path. (E55b bugfix: a single
    // pass that *dropped* same-goal dups shed most of fulfill's fleet —
    // agents cluster on station goals — leaving thousands pathless and
    // livelocking PIBT. orz has spread goals so it never tripped.)
    std::deque<int> pending(agents.begin(), agents.end());
    bool stop = false;
    while (!pending.empty() && !stop &&
           std::chrono::steady_clock::now() < deadline) {
        std::vector<int> batch;
        std::unordered_set<int> bgoals;
        std::vector<int> deferred;
        while (!pending.empty() && (int)batch.size() < bmax) {
            const int ag = pending.front(); pending.pop_front();
            if (!bgoals.insert(lns.tasks[ag]).second) { deferred.push_back(ag); continue; }
            batch.push_back(ag);
        }
        // carry same-goal agents to the next batch (O(1) per defer)
        for (auto it = deferred.rbegin(); it != deferred.rend(); ++it)
            pending.push_front(*it);
        if (batch.empty()) break;
        std::vector<std::vector<int>> old_trajs(batch.size());
        for (size_t b = 0; b < batch.size(); b++) {
            old_trajs[b] = lns.trajs[batch[b]];
            // keep=ON: leave old paths in the flow (others visible; self subtracted).
            if (!keep && !lns.trajs[batch[b]].empty()) remove_traj(lns, batch[b]);
        }
        std::vector<s_node> results(batch.size());
        std::vector<uint8_t> okv(batch.size(), 0);
        // CRITICAL: lns.heuristics is an unordered_map<int,HeuristicTable> and
        // operator[] INSERTS a table on first touch of a goal. The parallel
        // region below indexes it per agent — concurrent first-touch of
        // distinct goals would rehash the map under other threads → memory
        // corruption / spin (the v7boot fulfill livelock). Pre-create every
        // batch goal's table HERE, single-threaded, so the parallel region
        // only EXPANDS distinct, already-present values (element pointers are
        // stable without a rehash). This is what the old serial bootstrap did
        // implicitly, and why frank_wolfe's identical parallel region is safe
        // (the bootstrap had already populated the tables before it ran).
        for (int ag : batch) (void)lns.heuristics[lns.tasks[ag]];
        #pragma omp parallel for num_threads(nthreads) schedule(dynamic, 1)
        for (int b = 0; b < (int)batch.size(); b++) {
            const int ag = batch[b];
            results[b] = astar(lns.env, lns.flow, lns.heuristics[lns.tasks[ag]],
                               lns.trajs[ag], pools[omp_get_thread_num()],
                               lns.env->curr_states[ag].location, lns.tasks[ag],
                               &(lns.neighbors), &deadline, keep);
            okv[b] = results[b].id != -1;
        }
        for (size_t b = 0; b < batch.size(); b++) {
            const int ag = batch[b];
            if (okv[b]) {
                if (keep && old_trajs[b].size() > 1) {
                    // astar overwrote trajs[ag] with new; old still in flow. Swap
                    // old back to remove it, then install + add new (net == legacy).
                    std::vector<int> nt = std::move(lns.trajs[ag]);
                    lns.trajs[ag] = old_trajs[b];
                    remove_traj(lns, ag);
                    lns.trajs[ag] = std::move(nt);
                }
                lns.goal_nodes[ag] = results[b];
                add_traj(lns, ag);
                update_dist_2_path(lns, ag);
                done++;
            } else {
                // keep=ON: old path never left the flow/trajs — nothing to do.
                if (!keep) {
                    lns.trajs[ag] = old_trajs[b];
                    if (!old_trajs[b].empty()) add_traj(lns, ag);
                }
                stop = true;  // deadline hit — match serial loop's break
            }
        }
    }
    return done;
}

void frank_wolfe(TrajLNS& lns,std::unordered_set<int>& updated, TimePoint timelimit){
    auto prof_t0 = std::chrono::steady_clock::now();
    update_fw_metrics(lns);
    if (g_prof) g_prof_fwm_us += std::chrono::duration_cast<std::chrono::microseconds>(
                                     std::chrono::steady_clock::now() - prof_t0).count();
    std::vector<FW_Metric> replan_order = lns.fw_metrics;
    assert(replan_order.size() == lns.env->num_of_agents);

    std::sort(replan_order.begin(), replan_order.end(),
    [](FW_Metric& a, FW_Metric& b)
    {
        if (a.deviation > b.deviation)
            return true;
        else if ( a.deviation < b.deviation)
            return false;
        
        if (a.last_replan_t < b.last_replan_t)
            return true;
        else if (a.last_replan_t > b.last_replan_t)
            return false;

        return a.rand > b.rand;
    });

    auto prof_loop0 = std::chrono::steady_clock::now();
    const int n = lns.env->num_of_agents;
    const int nthreads = tfog_eff_threads(lns.env->num_of_agents);
    static long long fw_replans = 0;
    if (nthreads > 1) {
        const bool keep = tfog_keep_others();
        auto& pools = tfog_pools(lns.env->map.size());
        int count = 0;
        while (std::chrono::steady_clock::now() < timelimit) {
            std::vector<int> batch;
            std::unordered_set<int> bgoals;
            const int bmax = tfog_bmax(nthreads);  // amortize fork/join + allocs
            for (int scanned = 0; (int)batch.size() < bmax && scanned < n;
                 scanned++) {
                const int cand = replan_order[count % n].id;
                count++;
                if (lns.traj_dists[cand].empty() || lns.trajs[cand].empty())
                    continue;
                if (!bgoals.insert(lns.tasks[cand]).second) continue;
                batch.push_back(cand);
            }
            if (batch.empty()) break;
            if (g_prof) { g_prof_batches++; g_prof_batch_agents += batch.size(); }
            auto prof_c0 = g_prof ? std::chrono::steady_clock::now() : prof_loop0;
            std::vector<std::vector<int>> old_trajs(batch.size());
            for (size_t b = 0; b < batch.size(); b++) {
                old_trajs[b] = lns.trajs[batch[b]];
                // keep=ON: leave every agent's old path in the flow during the
                // search (others stay visible; self is subtracted in astar).
                if (!keep) remove_traj(lns, batch[b]);
            }
            if (g_prof) g_prof_commit_us += std::chrono::duration_cast<std::chrono::microseconds>(
                                                std::chrono::steady_clock::now() - prof_c0).count();
            std::vector<s_node> results(batch.size());
            std::vector<uint8_t> okv(batch.size(), 0);
            auto prof_a0 = g_prof ? std::chrono::steady_clock::now() : prof_loop0;
            #pragma omp parallel for num_threads(nthreads) schedule(dynamic, 1)
            for (int b = 0; b < (int)batch.size(); b++) {
                const int ag = batch[b];
                results[b] = astar(lns.env, lns.flow,
                                   lns.heuristics[lns.tasks[ag]],
                                   lns.trajs[ag],
                                   pools[omp_get_thread_num()],
                                   lns.env->curr_states[ag].location,
                                   lns.tasks[ag], &(lns.neighbors),
                                   &timelimit, keep);
                okv[b] = results[b].id != -1;
            }
            if (g_prof) g_prof_astar_us += std::chrono::duration_cast<std::chrono::microseconds>(
                                               std::chrono::steady_clock::now() - prof_a0).count();
            auto prof_c1 = g_prof ? std::chrono::steady_clock::now() : prof_loop0;
            bool deadline_hit = false;
            for (size_t b = 0; b < batch.size(); b++) {
                const int ag = batch[b];
                if (okv[b]) {
                    if (keep) {
                        // astar overwrote trajs[ag] with the NEW path; old path is
                        // still in the flow. Swap old back in to remove it, then
                        // install + add the new path. Net flow update == legacy.
                        std::vector<int> nt = std::move(lns.trajs[ag]);
                        lns.trajs[ag] = old_trajs[b];
                        if (lns.trajs[ag].size() > 1) remove_traj(lns, ag);
                        lns.trajs[ag] = std::move(nt);
                    }
                    lns.goal_nodes[ag] = results[b];
                    add_traj(lns, ag);
                    update_dist_2_path(lns, ag);
                    fw_replans++;
                } else {
                    // keep=ON: old path never left the flow/trajs — nothing to do.
                    if (!keep) {
                        lns.trajs[ag] = old_trajs[b];
                        add_traj(lns, ag);
                    }
                    deadline_hit = true;
                }
            }
            // E54c: do NOT split dist2path into a second parallel region —
            // zero dose gain on orz (588k vs 590k) and −42% on the gauntlet
            // (g8 head-to-head 210 vs 122): the extra fork/join per batch
            // costs more than the serialized work it saves.
            if (g_prof) g_prof_commit_us += std::chrono::duration_cast<std::chrono::microseconds>(
                                                std::chrono::steady_clock::now() - prof_c1).count();
            if (deadline_hit) break;
        }
        if (g_prof) {
            g_prof_loop_us += std::chrono::duration_cast<std::chrono::microseconds>(
                                  std::chrono::steady_clock::now() - prof_loop0).count();
            // E55b: true Amdahl-serial = boot + fwm + commit (remove/add/
            // dist2path); astar is the only parallel work. fill = avg batch
            // size / bmax (low ⇒ goal-dedup is starving the threads).
            long long ser = g_prof_boot_us + g_prof_fwm_us + g_prof_commit_us;
            long long tot = ser + g_prof_astar_us;
            if (lns.env->curr_timestep % 1000 == 0)
                fprintf(stderr, "[prof] t=%d boot=%lldms(%lld) fwm=%lldms astar=%lldms "
                        "commit=%lldms loop=%lldms(%lld) fill=%.1f/%d serial%%=%.0f\n",
                        lns.env->curr_timestep,
                        g_prof_boot_us/1000, g_prof_boot_replans, g_prof_fwm_us/1000,
                        g_prof_astar_us/1000, g_prof_commit_us/1000,
                        g_prof_loop_us/1000, fw_replans,
                        (double)g_prof_batch_agents/std::max(1LL,g_prof_batches),
                        nthreads*8, 100.0*ser/std::max(1LL,tot));
        }
        if (getenv("LORR_FW_LOG"))
            fprintf(stderr, "[fw] t=%d replans_total=%lld\n",
                    lns.env->curr_timestep, fw_replans);
        return;
    }

    int count=0;
    int a, index;
    while (std::chrono::steady_clock::now() < timelimit){
        index = count%lns.env->num_of_agents;
        a = replan_order[index].id;
        count++;
        if (lns.traj_dists[a].empty() || lns.trajs[a].empty()){
            continue;
        }
        std::vector<int> old_traj = lns.trajs[a];
        remove_traj(lns,a);
        if (!update_traj(lns,a, &timelimit)){
            lns.trajs[a] = old_traj;
            add_traj(lns,a);
            break;
        }
        fw_replans++;
    }
    if (g_prof) {
        g_prof_loop_us += std::chrono::duration_cast<std::chrono::microseconds>(
                              std::chrono::steady_clock::now() - prof_loop0).count();
        if (lns.env->curr_timestep % 1000 == 0)
            fprintf(stderr, "[prof] t=%d boot=%lldms(%lld) fwm=%lldms loop=%lldms(%lld) "
                    "serial%%=%.0f\n", lns.env->curr_timestep,
                    g_prof_boot_us/1000, g_prof_boot_replans, g_prof_fwm_us/1000,
                    g_prof_loop_us/1000, fw_replans,
                    100.0*(g_prof_boot_us+g_prof_fwm_us)/
                    std::max(1LL, g_prof_boot_us+g_prof_fwm_us+g_prof_loop_us));
    }
    if (getenv("LORR_FW_LOG"))
        fprintf(stderr, "[fw] t=%d replans_total=%lld\n",
                lns.env->curr_timestep, fw_replans);
    return;

}




void update_dist_2_path(TrajLNS& lns, int i){
    init_dist_2_path(lns.traj_dists[i], lns.env, lns.trajs[i]);
}

//compute distance table for each traj
void init_dist_table(TrajLNS& lns, int amount){

    int count = 0;
    for (int i=0 ; i <lns.env->num_of_agents; i++){
                // std::cout<<i<<";";
        if (count >= amount){
            break;
        }
        if(!lns.trajs[i].empty() && lns.trajs[i].size() == get_heuristic(lns.heuristics[lns.trajs[i].back()], lns.env,lns.trajs[i].front(),&(lns.neighbors)))
            continue;
        if(!lns.trajs[i].empty() && lns.traj_dists[i].empty()){
            init_dist_2_path(lns.traj_dists[i], lns.env, lns.trajs[i]);
            count++;
            lns.dist2path_inited++;
        }

    }
}

//update traj and distance table for agent i
bool update_traj(TrajLNS& lns, int i, const TimePoint* deadline){
    int start = lns.env->curr_states[i].location;
    int goal = lns.tasks[i];
    s_node goal_node = astar(lns.env,lns.flow, lns.heuristics[goal],lns.trajs[i],lns.mem,start,goal, &(lns.neighbors), deadline);
    if (goal_node.id == -1){
        return false;
    }
    lns.goal_nodes[i] = goal_node;
    add_traj(lns,i);
    update_dist_2_path(lns,i);
    return true;
}

}
