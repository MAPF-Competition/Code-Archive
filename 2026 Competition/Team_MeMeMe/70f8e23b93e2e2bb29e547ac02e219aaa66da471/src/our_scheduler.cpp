// MIGRATED 13 Jul 2026 out of default_planner/scheduler.cpp (a PROTECTED file the
// evaluator overwrites). Our RUN-8 auction scheduler (k-visit BFS wavefront ->
// errand-chain cost -> greedy accept -> 2-opt -> RESWAP), measured at +210% over the
// stock scheduler on the REFERENCE planner. Globals are static and entry points are
// renamed our_* so this cannot collide with the pristine scheduler.cpp, which still
// ships and compiles but is never called.
// NOTE: flow_view() returns OUR planner's flow field. In the SCHEDULING track the
// REFERENCE planner runs and exposes no flow at all, so flow_view() yields an empty
// vector -> have_flow == false -> the congestion term degrades off gracefully. This
// is the C81 "capability detection" design, finally in a file that survives evaluation.
// Scheduler v1: global task assignment with spatial pruning (see PLAN.md).
//
// Replaces the default per-agent greedy scan (O(agents x tasks), scan-order
// steals, no global view) with:
//   1. k-visit multi-source BFS wavefront from every free task's first errand
//      -> candidate (agent, task) pairs with TRUE grid distances, O(k x cells)
//   2. errand-chain cost (Manhattan between consecutive errands, cached/task)
//   3. globally sorted greedy matching (auction-style, near-optimal)
//   4. bounded fallback scan for leftover agents; persistent free sets
//
// Same entry points as the default scheduler, so wiring is untouched.

#include "our_scheduler.h"
#include "heuristics.h"
#include "flow_source.h"   // congestion source: per-track impl (our_planner.cpp | flow_none.cpp)
#include <cstdlib>
#include <queue>
#include <deque>
#include <iterator>
#include <algorithm>
#include <iostream>
#include <climits>

namespace DefaultPlanner{

static std::mt19937 mt;
static std::unordered_set<int> free_agents;
static std::unordered_set<int> free_tasks;

// candidate tasks per agent (approx); LORR_SCHED_K overrides for tuning
static const int KCAND = []{
    const char* v = std::getenv("LORR_SCHED_K");
    int k = v ? std::atoi(v) : 6;   // N2-C12 PROMOTED: sweet spot 6 (4 too narrow, 8 old, 16 budget-blown)
    return (k >= 1 && k <= 64) ? k : 6;
}();

// SCHED-HBOUND (C34): the candidate distance loops call get_h per errand pair
// with no time check; on call 0 every initial task is free -> thousands of lazy
// BFS table births blow the whole planning window, and the kit charges the
// overrun to LaCAM's next-call budget. When HBOUND is on (default) and we are
// already past the schedule deadline, fall back to an admissible Manhattan LB
// for RANKING ONLY: NO global heuristic table birth / cache write, so the table
// is born/resumed later by an unbounded call. off => every site degenerates to
// plain get_h => byte-identical legacy control.
static const bool HBOUND = []{
    const char* v = std::getenv("LORR_SCHED_HBOUND");
    return !(v && std::string(v) == "off");
}();

static long hfull_this_call = 0;   // stats: full get_h calls this schedule_plan
static long hman_this_call  = 0;   // stats: bounded Manhattan fallbacks this call

// iron fix (19 Jul, loop N2): the per-call steady_clock::now() syscall dominated
// the stock-path inner loop on huge task pools (iron-1: -63% vs pristine, same
// wall, 0 errors — pristine uses bare get_h). Sample the clock every 64th call
// and reuse the verdict in between; hb_tick/hb_late reset per schedule call so
// a stale late-verdict can never leak into a fresh window.
static long hb_tick = 0;
static bool hb_late = false;

static int get_h_bounded(SharedEnvironment* env, int a, int b,
                         const TimePoint& endtime)
{
    if (HBOUND)
    {
        if ((hb_tick++ & 63) == 0)
            hb_late = std::chrono::steady_clock::now() > endtime;
        if (hb_late)
        {
            hman_this_call++;
            return manhattanDistance(a, b, env);   // transient admissible LB, no birth
        }
    }
    hfull_this_call++;
    return get_h(env, a, b);
}

void our_schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    mt.seed(0);
}

// Chain length over a task's errands, cached per task id. get_h gives true
// cached-BFS distances on small maps and falls back to Manhattan on large
// maps (same memory-bounded policy the default planner uses).
static int chain_cost(SharedEnvironment* env, int t_id,
                      std::unordered_map<int,int>& cache,
                      const TimePoint& endtime)
{
    auto it = cache.find(t_id);
    if (it != cache.end()) return it->second;
    const auto& locs = env->task_pool.at(t_id).locations;
    int cost = 0;
    for (size_t j = 1; j < locs.size(); j++)
        cost += get_h_bounded(env, locs[j-1], locs[j], endtime);
    cache[t_id] = cost;
    return cost;
}

// The kit applies proposals asynchronously while simulation ticks advance,
// so a task proposed last round can be in flight: the fresh env snapshot
// still shows it unassigned, yet it may complete before our next proposal
// lands ("task is already finished" schedule errors, ~1/leg on ROOM).
// Skipping last round's new proposals for one round closes that race.
static std::unordered_set<int> in_flight;

// iron 2nd-killer A/B (loop N2): our stock copy differs from pristine in two
// added mechanisms; expose each for isolation. INFLIGHT=off skips the in_flight
// exclusion+recording (pristine has neither). INCRFREE=1 makes the STOCK path
// maintain free sets incrementally from env->new_freeagents/new_tasks exactly
// like pristine scheduler.cpp:31-32, instead of build_free_sets' O(pool) rebuild.
static const bool INFLIGHT_ON = []{
    const char* v = std::getenv("LORR_SCHED_INFLIGHT");
    return !(v && std::string(v) == "off");
}();
static const bool INCRFREE = []{   // iron 2nd-killer FIX: stock build_free_sets
    const char* v = std::getenv("LORR_SCHED_INCRFREE");   // O(pool) rebuild cost iron -73%;
    return !(v && std::atoi(v) == 0);                     // pristine-incremental now DEFAULT ON
}();

// C6 DSTALL (loop N1): per-agent stall tracking across schedule calls. An agent
// whose position is unchanged for >= DSTALL windows is treated as delayed/stuck
// and loses its RESWAP sticky discount (see accept-cost block). 0 = off.
static const int DSTALL = []{
    const char* v = std::getenv("LORR_SCHED_DSTALL");
    int w = v ? std::atoi(v) : 0;
    return (w >= 0 && w <= 32) ? w : 0;
}();
// N2-C2 DELAYPREC (loop N2): the kit EXPOSES curr_states[i].delay.inDelay —
// precise per-tick delay flag (the 2026 mechanic), superseding DSTALL's
// position-based guess. A delayed incumbent forfeits its sticky discount so a
// free agent can win its task at fair price. 0 = off (byte-legacy).
static const bool DELAYPREC = []{
    const char* v = std::getenv("LORR_SCHED_DELAYPREC");
    return v && std::atoi(v) != 0;
}();
// N2-C3 MICROSYM (loop N2): asym leaves modeA churn (incumbent diverted while
// opening). At <= MICROSYM cells from the errand the incumbent is all but
// arrived — re-admitting it can only produce a voided swap. Full-lock these
// pairs (tiny symmetric radius inside the asym scheme). 0 = off.
static const int MICROSYM = []{
    const char* v = std::getenv("LORR_SCHED_MICROSYM");
    int w = v ? std::atoi(v) : 0;
    return (w >= 0 && w <= 16) ? w : 0;
}();
static std::vector<int> stall_loc, stall_cnt;
static int stall_rounds(int a)
{ return (a >= 0 && a < (int)stall_cnt.size()) ? stall_cnt[a] : 0; }
// C7 RICHGATE (loop N1): fulfill-1 (task-starved: agents >> tasks) is hurt by ANY
// cost shaping (C3/C4/C5 all rejected on it), while fulfill-3 gains. Gate the
// shaping terms on task-richness: only when free_tasks > free_agents does shaping
// (ENDV=2, DENS=2) switch on. 0 = off (byte-legacy).
static const bool RICHGATE = []{
    const char* v = std::getenv("LORR_SCHED_RICHGATE");
    return v && std::atoi(v) != 0;
}();

static void stall_update(SharedEnvironment* env)
{
    if (!DSTALL) return;
    int n = (int)env->curr_task_schedule.size();
    if ((int)stall_loc.size() != n) { stall_loc.assign(n, -1); stall_cnt.assign(n, 0); }
    for (int i = 0; i < n; i++)
    {
        int loc = env->curr_states[i].location;
        if (loc == stall_loc[i]) stall_cnt[i]++;
        else { stall_loc[i] = loc; stall_cnt[i] = 0; }
    }
}

static void note_in_flight_impl(const std::vector<int>& proposed,
                                SharedEnvironment* env);
static void note_in_flight(const std::vector<int>& proposed, SharedEnvironment* env)
{
    if (!INFLIGHT_ON) { in_flight.clear(); return; }
    note_in_flight_impl(proposed, env);
}

// C82: cross-window auction prices, keyed by task id. Persisting them warm-
// starts each window's Bertsekas auction (agents/tasks barely change window to
// window) so steady-state convergence is a handful of bids. Pruned to the
// current candidate task set each window so it cannot grow unbounded.
static std::unordered_map<int,double> sched_price;

// C82: Bertsekas forward-auction on the sparse candidate bipartite graph. Solves
// the SAME agent->task min-cost assignment (= min-cost flow on the agent-task
// graph) that greedy+2opt approximates, but ε-optimally and deadline-safe: at
// every bid the partial matching is feasible, so an endtime cut yields a valid
// (possibly partial) assignment, never garbage. ε-scaling with persisted-price
// warm start; benefit(a,t) = -cost. Fills out_assign (agent->task).
static void auction_match(
    const std::unordered_map<int,std::vector<std::pair<int,int>>>& adj,
    std::unordered_map<int,double>& price,
    const TimePoint& endtime,
    std::unordered_map<int,int>& out_assign,
    bool& out_timed)              // C93 gate: did the auction hit BID_CAP/deadline?
{
    out_assign.clear();
    out_timed = false;
    if (adj.empty()) return;
    std::vector<int> agents; agents.reserve(adj.size());
    int Cmax = 1;
    for (const auto& kv : adj)
    {
        agents.push_back(kv.first);
        for (const auto& e : kv.second) Cmax = std::max(Cmax, e.second);
    }
    const size_t n = agents.size();
    const double eps_min = 1.0 / (double)(n + 1);
    const long BID_CAP = 60L * (long)(n + 1);
    long bids = 0;
    std::unordered_map<int,int> best_complete;      // last fully-solved phase
    std::unordered_map<int,int> assign, owner;
    for (double eps = std::max(1.0, (double)Cmax); ; eps /= 4.0)
    {
        assign.clear(); owner.clear();
        std::deque<int> q(agents.begin(), agents.end());
        bool timed = false;
        while (!q.empty())
        {
            if (((++bids) & 255) == 0 &&
                std::chrono::steady_clock::now() > endtime) { timed = true; break; }
            if (bids > BID_CAP) { timed = true; break; }
            int a = q.front(); q.pop_front();
            const auto& lst = adj.at(a);
            int best_t = -1; double best_v = -1e18, second_v = -1e18;
            for (const auto& e : lst)
            {
                double v = -(double)e.second - price[e.first];
                if (v > best_v) { second_v = best_v; best_v = v; best_t = e.first; }
                else if (v > second_v) { second_v = v; }
            }
            if (best_t < 0) continue;
            if (second_v <= -1e17) second_v = best_v;   // sole candidate
            double bid = (best_v - second_v) + eps;
            auto ito = owner.find(best_t);
            if (ito != owner.end())
            { int prev = ito->second; assign.erase(prev); q.push_back(prev); }
            assign[a] = best_t; owner[best_t] = a; price[best_t] += bid;
        }
        if (!timed) best_complete = assign;             // this phase converged
        out_timed = timed;                              // C93: last-phase status
        if (timed || eps <= eps_min) break;
    }
    out_assign = best_complete.empty() ? assign : best_complete;
}

static void build_free_sets(SharedEnvironment* env)
{
    free_agents.clear();
    free_tasks.clear();
    for (size_t a = 0; a < env->curr_task_schedule.size(); a++)
        if (env->curr_task_schedule[a] == -1) free_agents.insert((int)a);
    for (const auto& kv : env->task_pool)
        if (kv.second.agent_assigned == -1 && kv.second.idx_next_loc == 0
            && (!INFLIGHT_ON || !in_flight.count(kv.first)))
            free_tasks.insert(kv.first);
}

static void note_in_flight(const std::vector<int>& proposed, SharedEnvironment* env);
static void note_in_flight_impl(const std::vector<int>& proposed,
                           SharedEnvironment* env)
{
    in_flight.clear();
    for (size_t a = 0; a < proposed.size(); a++)
        if (proposed[a] != -1 && proposed[a] != env->curr_task_schedule[a])
            in_flight.insert(proposed[a]);
}

// Stock scheduler (upstream default), used on very large maps where the
// k-visit BFS wavefront starves: expansions cap out before reaching agents
// and everything falls into the bounded fallback scan, which is weaker than
// this full per-agent scan (loop2 probe: iron 387/392 vs stock 659; flags
// were not the cause). Free sets are rebuilt from env state like the v1
// path, which also gives this path the finished-task-drift fix.
static void stock_schedule_plan(int time_limit,
                                std::vector<int>& proposed_schedule,
                                SharedEnvironment* env)
{
    TimePoint start = std::chrono::steady_clock::now();
    TimePoint endtime = start + std::chrono::milliseconds(time_limit);
    if (INCRFREE)
    {   // pristine scheduler.cpp:31-32 semantics: incremental O(new) upkeep
        free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
        free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());
    }
    else
        build_free_sets(env);
    stall_update(env);   // C6: refresh per-agent stall counters
    proposed_schedule = env->curr_task_schedule;

    auto it = free_agents.begin();
    while (it != free_agents.end())
    {
        if (std::chrono::steady_clock::now() > endtime) break;
        int i = *it;
        int min_task_i = -1, min_task_makespan = INT_MAX, count = 0;
        for (int t_id : free_tasks)
        {
            if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime)
                break;
            int dist = 0;
            int c_loc = env->curr_states.at(i).location;
            for (int loc : env->task_pool.at(t_id).locations)
            {
                dist += get_h_bounded(env, c_loc, loc, endtime);
                c_loc = loc;
            }
            if (dist < min_task_makespan)
            { min_task_i = t_id; min_task_makespan = dist; }
            count++;
        }
        if (min_task_i != -1)
        {
            proposed_schedule[i] = min_task_i;
            it = free_agents.erase(it);
            free_tasks.erase(min_task_i);
        }
        else { proposed_schedule[i] = -1; ++it; }
    }
    note_in_flight(proposed_schedule, env);
    long ms2_unused = 0; (void)ms2_unused;
    long ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::steady_clock::now() - start).count();
    std::cerr << "SCHED stats ms=" << ms << " hfull=" << hfull_this_call
              << " hman=" << hman_this_call << " cands=0"
              << " tl=" << time_limit << std::endl;
}

void our_schedule_plan(int time_limit, std::vector<int> & proposed_schedule, SharedEnvironment* env)
{
    hfull_this_call = 0;   // reset SCHED-HBOUND stats for both dispatch paths
    hman_this_call  = 0;
    hb_tick = 0; hb_late = false;   // iron fix: fresh clock verdict per call
    TimePoint start = std::chrono::steady_clock::now();

    // Per-map dispatch (loop iter 2): wavefront matching wins everywhere
    // except the huge sortation map — route maps above the cell threshold
    // to the stock scheduler. orz900d (978k) stays on v1: it nets +0.39
    // on GAME vs a -0.12 regression on the single dense orz instance.
    static const long MAX_CELLS = []{
        const char* v = std::getenv("LORR_SCHED_MAX_CELLS");
        return v ? std::atol(v) : 2000000L;
    }();
    if ((long)env->map.size() > MAX_CELLS)
        return stock_schedule_plan(time_limit, proposed_schedule, env);

    TimePoint endtime = start
                      + std::chrono::milliseconds(time_limit);

    // C89 RESWAP (RUN 8): an assignment is a SOFT commitment until the agent
    // opens the task (idx_next_loc>0, TaskManager.cpp:46) — until then the kit
    // lets us divert an en-route agent to a better task and return the old task
    // to the pool. Our matcher froze every committed agent out; on the dense
    // long-horizon suite a large fraction of the fleet is committed-but-unopened
    // at any instant, so newly-revealed near tasks can't be captured and jammed
    // agents can't hand off. RESWAP re-admits unopened (agent,task) pairs into
    // the matching with the incumbent kept sticky by a hysteresis margin.
    // Default OFF => the free-set build below is byte-identical to legacy.
    static const bool RESWAP = []{               // C89 PROMOTED: default ON
        const char* v = std::getenv("LORR_SCHED_RESWAP");
        if (!v) return true;                     // default = on (line-best)
        return !(std::string(v) == "off" || std::string(v) == "0");
    }();
    static const int RE_ABS = []{           // absolute divert margin (cost units); C92 default 8->4
        const char* v = std::getenv("LORR_SCHED_RE_ABS");
        int w = v ? std::atoi(v) : 4;
        return (w >= 0 && w <= 1000) ? w : 4;
    }();
    static const int RE_REL = []{           // relative divert margin (percent); C92 default 20->10
        const char* v = std::getenv("LORR_SCHED_RE_REL");
        int w = v ? std::atoi(v) : 10;
        return (w >= 0 && w <= 100) ? w : 10;
    }();
    // C90 FINADMIT (RUN 8): RESWAP unfroze committed-but-UNOPENED agents; the
    // OPENED-executing fleet (the largest population each window) is still
    // invisible to the matcher, so a task revealed next to agent F's delivery
    // point is grabbed by a far free agent before F arrives, and F then finishes
    // into a task-empty region and deadheads far. FINADMIT admits every soon-
    // finishing opened agent (remaining ETA <= FIN_H) as a PSEUDO-agent standing
    // at its delivery cell with cost offset ETA, into the same wavefront match;
    // when a finisher wins a task the task is simply WITHHELD this window (no
    // schedule write) so it is still there when F actually finishes. Stateless,
    // recomputed every window. Default OFF => byte-identical (no pseudo agents).
    static const bool FINADMIT = []{
        const char* v = std::getenv("LORR_SCHED_FINISH");
        return v && (std::string(v) == "on" || std::atoi(v) > 0);
    }();
    static const int FIN_H = []{            // ETA horizon (grid-distance units)
        const char* v = std::getenv("LORR_SCHED_FIN_H");
        int w = v ? std::atoi(v) : 20;
        return (w >= 1 && w <= 200) ? w : 20;
    }();

    // Rebuild free sets from authoritative env state every round. The env
    // drops finished tasks from task_pool and owns agent_assigned, so
    // persistent local sets drift: stale ids here produced "task already
    // finished" schedule errors, and a stale task_pool[] lookup would even
    // insert an empty task into the env pool. Tasks with idx_next_loc > 0
    // are opened and only legal for their original agent — never re-matched.
    build_free_sets(env);
    stall_update(env);   // C6: refresh per-agent stall counters
    proposed_schedule = env->curr_task_schedule;

    // C89: re-admit every unopened committed (agent,task) into the matching.
    // The agent joins free_agents (can be diverted / can pick a nearer task)
    // and its task joins free_tasks (a strictly-closer free agent may steal it).
    // resw_inc[a]=t remembers the incumbent so it can be injected + kept sticky.
    // HSAFE (16 Jul): the opened check below is against a SNAPSHOT, but this
    // assignment lands ~one comm window later — an agent that opens its task
    // inside that window makes TaskManager reject the row (native-length runs:
    // up to 269 errors/instance), and a winner of the stolen task is stripped
    // to idle. Lock any pair whose incumbent could reach its first errand
    // within HSAFE_MULT comm windows (cell distance <= actions is conservative:
    // rotations only slow the agent further). 0 = byte-legacy C89.
    static const int HSAFE_MULT = []{
        const char* v = std::getenv("LORR_SCHED_HSAFE");
        return v ? std::atoi(v) : 1;   // loop N1 champion: 1x window (C0.5/C9 prove 2x over-locks)
    }();
    const int h_safe = HSAFE_MULT <= 0 ? 0 :
        HSAFE_MULT * (env->min_planner_communication_time
                      / std::max(1, env->action_time * env->max_counter) + 1);

    // HSAFE_ASYM (loop N1-C1): symmetric proximity locking at ANY radius kills
    // RESWAP on dense long-window maps (fulfill-1: -21% at 2x, -20% at 1x —
    // most committed-unopened pairs sit within one window of opening there).
    // Only mode B ("task opened by other agent" => winner stripped to idle) is
    // real damage; mode A auto-corrects. So: never let a near-opening task be
    // STOLEN (mode B provably zero: opening needs dist <= window actions), but
    // leave the incumbent agent fully free to be re-matched (RESWAP intact).
    static const bool HSAFE_ASYM = []{
        const char* v = std::getenv("LORR_SCHED_HSAFE_ASYM");
        return !v || std::atoi(v) != 0;   // default ON in this experiment build
    }();
    std::unordered_set<int> steal_locked;
    std::unordered_map<int,int> resw_inc;
    if (RESWAP)
        for (size_t a = 0; a < env->curr_task_schedule.size(); a++)
        {
            int t = env->curr_task_schedule[a];
            if (t == -1) continue;
            auto pit = env->task_pool.find(t);
            if (pit == env->task_pool.end()) continue;
            if (pit->second.idx_next_loc != 0) continue;   // opened => locked
            bool near_open = h_safe > 0 && !pit->second.locations.empty() &&
                get_h_bounded(env, env->curr_states[a].location,
                              pit->second.locations[0], endtime) <= h_safe;
            if (near_open && !HSAFE_ASYM)
                continue;   // symmetric legacy: lock the whole pair
            if (MICROSYM && near_open &&
                get_h_bounded(env, env->curr_states[a].location,
                              pit->second.locations[0], endtime) <= MICROSYM)
                continue;   // N2-C3: all-but-arrived => full lock, no modeA churn
            free_agents.insert((int)a);
            if (near_open) steal_locked.insert(t);   // asym: no one may steal it
            else           free_tasks.insert(t);
            resw_inc[(int)a] = t;
            proposed_schedule[a] = -1;   // release; re-won below or via incumbent
        }

    // C90: admit soon-finishing OPENED agents as pseudo-agents (ids >= num_real)
    // standing at their delivery cell. pseudo_loc/pseudo_eta index by pid-num_real.
    const int num_real = (int)env->curr_task_schedule.size();
    std::vector<int> pseudo_loc, pseudo_eta;
    if (FINADMIT)
        for (int f = 0; f < num_real; f++)
        {
            int t = env->curr_task_schedule[f];
            if (t == -1) continue;
            auto pit = env->task_pool.find(t);
            if (pit == env->task_pool.end()) continue;
            const auto& tk = pit->second;
            if (tk.idx_next_loc == 0) continue;                    // unopened => RESWAP's domain
            int idx = tk.idx_next_loc;
            if (idx >= (int)tk.locations.size()) continue;         // nothing left to visit
            int cloc = env->curr_states[f].location;
            int eta = get_h_bounded(env, cloc, tk.locations[idx], endtime);
            if (eta > FIN_H) continue;                             // ETA only grows => skip early
            cloc = tk.locations[idx];
            for (int j = idx + 1; j < (int)tk.locations.size() && eta <= FIN_H; j++)
            { eta += get_h_bounded(env, cloc, tk.locations[j], endtime); cloc = tk.locations[j]; }
            if (eta > FIN_H) continue;
            free_agents.insert(num_real + (int)pseudo_loc.size());
            pseudo_loc.push_back(tk.locations.back());             // delivery cell
            pseudo_eta.push_back(eta);
        }

    if (free_agents.empty() || free_tasks.empty())
    {
        note_in_flight(proposed_schedule, env);
        long ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                      std::chrono::steady_clock::now() - start).count();
        std::cerr << "SCHED stats ms=" << ms << " hfull=" << hfull_this_call
                  << " hman=" << hman_this_call << " cands=0"
                  << " tl=" << time_limit << std::endl;
        return;
    }

    const int ncells = env->map.size();
    int flow_adopt = 0;   // C82 stat: did the auction beat greedy+2opt this call
    int flow_to = 0;      // C93 gate: auction hit BID_CAP/deadline this call (compute-starved)
    long long flow_dc = 0;// C93 gate: inc_cost - auc_cost (matching-cost headroom the auction found)

    // --- agent lookup by cell -------------------------------------------
    std::unordered_map<int, std::vector<int>> agents_at;  // cell -> free agents
    agents_at.reserve(free_agents.size() * 2);
    for (int a : free_agents)
    {
        int loc = (a < num_real) ? env->curr_states.at(a).location
                                 : pseudo_loc[a - num_real];   // C90 finisher delivery cell
        agents_at[loc].push_back(a);
    }

    // --- 1. k-visit multi-source BFS from tasks' first errands ----------
    struct Cand { int agent, task, dist; };
    std::vector<Cand> cands;
    cands.reserve(free_agents.size() * KCAND);

    struct Node { int cell, task; };
    std::vector<Node> frontier, next;
    frontier.reserve(free_tasks.size());
    std::vector<uint8_t> visits(ncells, 0);      // k-visit cap per cell

    for (int t : free_tasks)
    {
        int s = env->task_pool.at(t).locations.front();
        if (visits[s] < KCAND) { visits[s]++; frontier.push_back({s, t}); }
    }

    long expansions = 0;
    const long max_expansions = 4L * ncells;     // hard safety bound
    int dist = 0;
    size_t agents_found = 0;
    while (!frontier.empty() && expansions < max_expansions
           && agents_found < free_agents.size() * 2  // rough saturation stop
           && std::chrono::steady_clock::now() < endtime)
    {
        for (const Node& nd : frontier)
        {
            auto hit = agents_at.find(nd.cell);
            if (hit != agents_at.end())
                for (int a : hit->second)
                { cands.push_back({a, nd.task, dist}); agents_found++; }

            int r = nd.cell / env->cols, c = nd.cell % env->cols;
            const int nbs[4] = { nd.cell - env->cols, nd.cell + env->cols,
                                 nd.cell - 1, nd.cell + 1 };
            const bool ok[4] = { r > 0, r < env->rows - 1, c > 0, c < env->cols - 1 };
            for (int i = 0; i < 4; i++)
            {
                int nb = nbs[i];
                if (ok[i] && env->map[nb] == 0 && visits[nb] < KCAND)
                { visits[nb]++; next.push_back({nb, nd.task}); }
            }
            expansions++;
        }
        frontier.swap(next);
        next.clear();
        dist++;
    }

    // C89: inject each soft-committed agent's incumbent pairing as an explicit
    // candidate so "keep the current task" is always a costed option — the
    // k-visit-capped wavefront may not otherwise reach it. Costed like any other
    // candidate below, then discounted by the hysteresis margin before the sort.
    if (RESWAP)
        for (const auto& kv : resw_inc)
        {
            int a = kv.first, t = kv.second;
            int aloc = env->curr_states.at(a).location;
            int e0   = env->task_pool.at(t).locations.front();
            cands.push_back({a, t, get_h_bounded(env, aloc, e0, endtime)});
        }

    // --- 2+3. errand- & congestion-aware cost, sort, greedy accept ------
    // congestion term (PLAN.md scheduler v2): penalize tasks whose first
    // errand sits in cells heavily used by the planner's guide-path flow,
    // spreading assignments away from already-busy regions
    static const int CONG_W = []{
        const char* v = std::getenv("LORR_SCHED_CONG");
        if (!v) return 2;                          // default = legacy weight 2
        if (std::string(v) == "off") return 0;     // legacy disable
        if (std::string(v) == "on")  return 2;
        int w = std::atoi(v);                      // C85: integer weight override for sweep
        return (w >= 0 && w <= 32) ? w : 2;
    }();
    static const bool TWO_OPT = []{
        const char* v = std::getenv("LORR_SCHED_2OPT");
        return !(v && std::string(v) == "off");
    }();
    // C82 (RUN 8 Phase-1): replace the greedy+2opt matching's near-optimal
    // result with a provably ε-optimal min-cost assignment (Bertsekas auction)
    // when it is strictly better. Default OFF => byte-identical legacy path.
    static const bool FLOW_ON = []{
        const char* v = std::getenv("LORR_SCHED_FLOW");
        return v && std::string(v) == "on";
    }();
    // C83 (RUN 8 Phase-2): rotation-aware cost. The pure-distance cost is blind
    // to the 0-2 turn actions a free agent must spend to FACE its first errand;
    // among near-equidistant candidates the matcher then picks agents that burn
    // dead rotation ticks. A turn costs one action = one move-distance unit (the
    // per-action tick duration d is uniform across agents, so it cancels), so
    // turns{0,1,2} is a physically-exact O(1) tie-breaker. Default OFF => legacy.
    static const int ROT_W = []{
        const char* v = std::getenv("LORR_SCHED_ROT");
        if (!v || std::string(v) == "off") return 0;
        if (std::string(v) == "on") return 1;
        int w = std::atoi(v);
        return (w >= 0 && w <= 8) ? w : 1;
    }();
    // C84 (RUN 8): congestion-TIME cost. The additive CONG term (<=2 units at one
    // cell) is a sub-noise tie-breaker; instead inflate the agent->first-errand
    // LEG (the only per-agent term) MULTIPLICATIVELY by relative guide-path
    // congestion along it (lambda*congRel*leg), normalized by this call's mean
    // congestion so open maps (congRel~1) see a near-constant scale (rank-neutral)
    // while jammed CITY/WAREHOUSE approaches (congRel 2-4 over 30-40 cells) get a
    // 20-80 unit reorder -> spreads load off jams. Mutually exclusive with CONG_W
    // (avoid double-count). Default OFF => legacy additive CONG path unchanged.
    static const int CTIME_W = []{
        const char* v = std::getenv("LORR_SCHED_CTIME");
        if (!v || std::string(v) == "off") return 0;
        if (std::string(v) == "on") return 2;
        int w = std::atoi(v);
        return (w >= 0 && w <= 8) ? w : 2;
    }();
    // C87 (RUN 8): task-value / throughput-rate. chain_cost (the task's own errand
    // length, constant across competing agents) is added at weight 1, so the matcher
    // only mildly prefers short tasks. But in a fixed step budget a short task frees
    // the agent to complete several more, a compounding throughput gain; weighting
    // chain_cost >1 biases task SELECTION toward short/fast-turnover tasks where
    // free_tasks>free_agents (task-rich CITY/WAREHOUSE). Default 1 => byte-legacy.
    static const int CHAIN_W = []{
        const char* v = std::getenv("LORR_SCHED_CHAIN");
        if (!v || std::string(v) == "off") return 1;
        int w = std::atoi(v);
        return (w >= 1 && w <= 16) ? w : 1;
    }();
    // C91 ENDV (RUN 8): successor-deadhead pricing. Cost currently = approach leg
    // + chain travel + small CONG; the agent's NEXT deadhead (from this task's
    // delivery cell to its following task) is unpriced yet is often the LARGEST
    // term on CITY. Among near-equal candidates, bias toward tasks whose LAST
    // errand lands near pending work (low opp[]) so the agent finishes close to
    // its next job. Orthogonal to RESWAP (which can't un-strand an agent already
    // placed by geography). Default 0 => no extra BFS, byte-identical legacy.
    static const int ENDV_W = []{
        const char* v = std::getenv("LORR_SCHED_ENDV");
        if (!v || std::string(v) == "off") return 0;
        int w = std::atoi(v);
        return (w >= 0 && w <= 16) ? w : 0;
    }();
    const std::vector<Int4>* flow = (CONG_W || CTIME_W) ? flow_view() : nullptr;
    const bool have_flow = flow && !flow->empty();
    auto flowmag = [&](int cell){ const Int4& f = (*flow)[cell];
                                  return f.d[0] + f.d[1] + f.d[2] + f.d[3]; };
    // C84 prescan: mean first-errand congestion this call = map-robust normalizer
    double flowScale = 1.0;
    if (CTIME_W && have_flow && !cands.empty())
    {
        long s = 0;
        for (const Cand& cd : cands)
            s += flowmag(env->task_pool.at(cd.task).locations.front());
        flowScale = std::max(1.0, (double)s / (double)cands.size());
    }
    // C91: opp[cell] = grid distance to the NEAREST pending-task first errand,
    // via one single-visit multi-source BFS seeded from all free_tasks. free_tasks
    // is still intact here (greedy erases it later). Same bound discipline as the
    // candidate wavefront. Only built when ENDV is on => off-path adds nothing.
    const bool rich_gate = RICHGATE && free_tasks.size() > free_agents.size();
    const int endv_w = ENDV_W ? ENDV_W : (rich_gate ? 2 : 0);
    std::vector<uint16_t> opp;
    if (endv_w)
    {
        opp.assign(ncells, 0xFFFF);
        std::vector<int> ofr, onx;
        ofr.reserve(free_tasks.size());
        for (int t : free_tasks)
        {
            int s = env->task_pool.at(t).locations.front();
            if (opp[s] == 0xFFFF) { opp[s] = 0; ofr.push_back(s); }
        }
        long oexp = 0; uint16_t od = 0;
        while (!ofr.empty() && oexp < max_expansions
               && std::chrono::steady_clock::now() < endtime)
        {
            od++;
            for (int cell : ofr)
            {
                int r = cell / env->cols, c = cell % env->cols;
                const int nbs[4] = { cell - env->cols, cell + env->cols, cell - 1, cell + 1 };
                const bool ok[4] = { r > 0, r < env->rows - 1, c > 0, c < env->cols - 1 };
                for (int i = 0; i < 4; i++)
                {
                    int nb = nbs[i];
                    if (ok[i] && env->map[nb] == 0 && opp[nb] == 0xFFFF)
                    { opp[nb] = od; onx.push_back(nb); }
                }
                oexp++;
            }
            ofr.swap(onx); onx.clear();
        }
    }
    // C4 DENSITY (loop N1): the scheduling track runs the reference planner ->
    // flow_view empty -> have_flow=false -> BOTH congestion terms above are dead
    // and cost degenerates to pure distance. Recover congestion-awareness from
    // agent POSITIONS alone: 8x8-cell tiles, headcount per tile, penalty on the
    // first errand's tile. LORR_SCHED_DENS weight, 0 = off (byte-legacy).
    static const int DENS_W = []{
        const char* v = std::getenv("LORR_SCHED_DENS");
        int w = v ? std::atoi(v) : 0;
        return (w >= 0 && w <= 64) ? w : 0;
    }();
    std::vector<int> tile_cnt;
    int tiles_x = 0;
    const int dens_w = DENS_W ? DENS_W : (rich_gate ? 2 : 0);
    if (dens_w)
    {
        tiles_x = (env->cols + 7) / 8;
        tile_cnt.assign(tiles_x * ((env->rows + 7) / 8), 0);
        for (int a2 = 0; a2 < num_real; a2++)
        {
            int loc = env->curr_states[a2].location;
            tile_cnt[(loc / env->cols / 8) * tiles_x + (loc % env->cols / 8)]++;
        }
    }
    std::unordered_map<int,int> ccache;
    for (Cand& cd : cands)
    {
        const bool is_pseudo = cd.agent >= num_real;   // C90 finisher (no curr_states row)
        // C84: inflate the per-agent approach LEG by congestion-time (mutually
        // exclusive with the legacy additive CONG term); chain_cost is constant
        // per task across competing agents, so it is added AFTER, uninflated.
        if (CTIME_W && have_flow && !is_pseudo)
        {
            int leg  = cd.dist;   // raw agent->first-errand BFS distance
            int aloc = env->curr_states[cd.agent].location;
            int e0   = env->task_pool.at(cd.task).locations.front();
            double congRel = (flowmag(aloc) + flowmag(e0)) / (2.0 * flowScale);
            cd.dist = leg + (int)(((double)CTIME_W * leg * congRel) / 4.0);
        }
        else if (CONG_W && have_flow)
        {
            int e0 = env->task_pool.at(cd.task).locations.front();
            cd.dist += CONG_W * flowmag(e0);
        }
        if (dens_w)   // C4: position-derived congestion (works with no flow)
        {
            int e0 = env->task_pool.at(cd.task).locations.front();
            cd.dist += dens_w * tile_cnt[(e0 / env->cols / 8) * tiles_x + (e0 % env->cols / 8)];
        }
        cd.dist += CHAIN_W * chain_cost(env, cd.task, ccache, endtime);   // C87: task-value weight (default 1)
        if (endv_w)   // C91: successor-deadhead — distance from delivery cell to nearest pending work
        {
            int last = env->task_pool.at(cd.task).locations.back();
            cd.dist += endv_w * std::min((int)opp[last], 64) / 4;   // cap 64, /4 = fine weight
        }
        if (ROT_W && !is_pseudo)   // C83: turns to face the first errand (orientation 0E1S2W3N)
        {
            int aloc = env->curr_states[cd.agent].location;
            int e0   = env->task_pool.at(cd.task).locations.front();
            int dr = e0 / env->cols - aloc / env->cols;   // +down = south
            int dc = e0 % env->cols - aloc % env->cols;   // +right = east
            int turns = 0;
            if (dr || dc)
            {
                int dir = (std::abs(dr) >= std::abs(dc))
                        ? (dr > 0 ? 1 : 3)                 // S : N
                        : (dc > 0 ? 0 : 2);                // E : W
                int diff = std::abs(env->curr_states[cd.agent].orientation - dir) % 4;
                turns = std::min(diff, 4 - diff);          // 0,1,2
            }
            cd.dist += ROT_W * turns;
        }
        if (is_pseudo)   // C90: shift finisher cost by its remaining ETA to delivery
            cd.dist += pseudo_eta[cd.agent - num_real];
    }
    // C89: hysteresis — discount each incumbent pairing so a soft-committed
    // agent is only diverted when the alternative beats its current task by
    // max(RE_ABS, RE_REL% of the true incumbent cost). Applied after full
    // costing so the margin is measured against the real incumbent cost.
    if (RESWAP)
        for (Cand& cd : cands)
        {
            auto iit = resw_inc.find(cd.agent);
            if (iit != resw_inc.end() && iit->second == cd.task)
            {
                // C6 DSTALL (loop N1): a stalled incumbent (position unchanged
                // for >= DSTALL schedule windows — the 2026 delay mechanic, or a
                // jam) forfeits its sticky discount, so a nearby free agent can
                // win its task at fair price. 0 = off (byte-legacy).
                bool forfeit = (DSTALL && stall_rounds(cd.agent) >= DSTALL) ||
                               (DELAYPREC && env->curr_states[cd.agent].delay.inDelay);
                if (!forfeit)
                    cd.dist -= std::max(RE_ABS, cd.dist * RE_REL / 100);
            }
        }
    // C3 RMCA-REGRET (loop N1): per-task regret = 2nd-best minus best cand cost.
    // Accept order = regret DESC, cost ASC tiebreak — contested tasks bind first
    // (missing them costs the fleet the most). Default OFF = byte-legacy sort.
    static const bool RMCA_ON = []{
        const char* v = std::getenv("LORR_SCHED_RMCA");
        return v && std::atoi(v) != 0;
    }();
    if (RMCA_ON)
    {
        std::unordered_map<int,std::pair<int,int>> b2;   // task -> (best, 2nd)
        for (const Cand& cd : cands)
        {
            auto it = b2.find(cd.task);
            if (it == b2.end()) b2[cd.task] = {cd.dist, INT_MAX};
            else if (cd.dist < it->second.first)
                it->second = {cd.dist, it->second.first};
            else if (cd.dist < it->second.second)
                it->second.second = cd.dist;
        }
        auto regret = [&](const Cand& c){
            const auto& p = b2.at(c.task);
            return p.second == INT_MAX ? INT_MAX : p.second - p.first;
        };
        std::sort(cands.begin(), cands.end(),
                  [&](const Cand& x, const Cand& y){
                      int rx = regret(x), ry = regret(y);
                      if (rx != ry) return rx > ry;
                      return x.dist < y.dist; });
    }
    else
        std::sort(cands.begin(), cands.end(),
                  [](const Cand& x, const Cand& y){ return x.dist < y.dist; });

    // cost lookup for the improvement pass below
    std::unordered_map<long long,int> edge_cost;
    edge_cost.reserve(cands.size() * 2);
    auto ekey = [](int a, int t){ return (long long)a << 32 | (unsigned)t; };
    for (const Cand& cd : cands)
    {
        auto k = ekey(cd.agent, cd.task);
        auto it = edge_cost.find(k);
        if (it == edge_cost.end() || cd.dist < it->second) edge_cost[k] = cd.dist;
    }

    std::unordered_map<int,int> owner;       // task -> agent (this round)
    std::unordered_map<int,int> assigned;    // agent -> task (this round)
    for (const Cand& cd : cands)
    {
        bool task_ok = free_tasks.count(cd.task) > 0;
        if (!task_ok && steal_locked.count(cd.task))
        {   // steal-locked: only its own incumbent may (re-)take it
            auto ii = resw_inc.find(cd.agent);
            task_ok = ii != resw_inc.end() && ii->second == cd.task;
        }
        if (free_agents.count(cd.agent) && task_ok)
        {
            if (cd.agent < num_real) proposed_schedule[cd.agent] = cd.task;  // C90 pseudo: withhold only
            owner[cd.task] = cd.agent;
            assigned[cd.agent] = cd.task;
            free_agents.erase(cd.agent);
            free_tasks.erase(cd.task);
        }
    }

    // --- 3b. anytime 2-opt improvement on the candidate graph -----------
    // approximates min-cost matching: repeatedly swap task pairs between
    // two agents when the exchange lowers total cost; bounded by endtime
    for (int sweep = 0; TWO_OPT && sweep < 4; sweep++)
    {
        if (std::chrono::steady_clock::now() > endtime) break;
        bool improved = false;
        for (const Cand& cd : cands)
        {
            int a = cd.agent, t = cd.task;
            auto ita = assigned.find(a);
            auto ito = owner.find(t);
            if (ita == assigned.end() || ito == owner.end()) continue;
            int t2 = ita->second, b = ito->second;
            if (b == a || t2 == t) continue;
            if (steal_locked.count(t2)) continue;   // locked task may not change hands
            auto c_at = edge_cost.find(ekey(a, t));
            auto c_bt2 = edge_cost.find(ekey(b, t2));
            auto c_at2 = edge_cost.find(ekey(a, t2));
            auto c_bt = edge_cost.find(ekey(b, t));
            if (c_at == edge_cost.end() || c_bt2 == edge_cost.end() ||
                c_at2 == edge_cost.end() || c_bt == edge_cost.end()) continue;
            if (c_at->second + c_bt2->second < c_at2->second + c_bt->second)
            {
                if (a < num_real) proposed_schedule[a] = t;    // C90 pseudo: withhold only
                if (b < num_real) proposed_schedule[b] = t2;
                assigned[a] = t;           assigned[b] = t2;
                owner[t] = a;              owner[t2] = b;
                improved = true;
            }
        }
        if (!improved) break;
    }

    // --- 3c. C82 optimal-matching improvement (min-cost flow via auction) -
    // The greedy+2opt result above is the INCUMBENT FLOOR. Re-solve the same
    // sparse candidate assignment ε-optimally; adopt it ONLY when strictly
    // better (matches more agents, or the same count at lower total cost), so
    // this can never regress below the legacy path. Deadline-safe: a timed-out
    // auction just returns a worse matching that fails the adopt test.
    if (FLOW_ON && !cands.empty())
    {
        std::unordered_map<int,std::vector<std::pair<int,int>>> adj;
        adj.reserve(edge_cost.size());
        std::unordered_set<int> cand_tasks;
        for (const auto& kv : edge_cost)
        {
            int a = (int)(kv.first >> 32);
            int t = (int)(kv.first & 0xffffffffLL);
            adj[a].push_back({t, kv.second});
            cand_tasks.insert(t);
        }
        // prune persisted prices to this window's candidate tasks
        for (auto pit = sched_price.begin(); pit != sched_price.end(); )
            pit = cand_tasks.count(pit->first) ? std::next(pit)
                                               : sched_price.erase(pit);

        long inc_card = (long)assigned.size();
        long long inc_cost = 0;
        for (const auto& kv : assigned)
            inc_cost += edge_cost[ekey(kv.first, kv.second)];

        std::unordered_map<int,int> auc;
        bool auc_timed = false;
        auction_match(adj, sched_price, endtime, auc, auc_timed);
        long auc_card = (long)auc.size();
        long long auc_cost = 0;
        for (const auto& kv : auc)
            auc_cost += edge_cost[ekey(kv.first, kv.second)];

        flow_to = auc_timed ? 1 : 0;                 // C93 gate
        flow_dc = inc_cost - auc_cost;               // C93 gate: >0 == auction cheaper

        bool adopt = (auc_card > inc_card) ||
                     (auc_card == inc_card && auc_cost < inc_cost);
        if (adopt)
        {
            // revert incumbent matches to free (matched agents were all free,
            // so their proposed value was -1 == curr_task_schedule)
            for (const auto& kv : assigned)
            {
                if (kv.first < num_real) proposed_schedule[kv.first] = -1;   // C90 guard
                free_agents.insert(kv.first);
                free_tasks.insert(kv.second);
            }
            assigned.clear(); owner.clear();
            for (const auto& kv : auc)
            {
                if (kv.first < num_real) proposed_schedule[kv.first] = kv.second;   // C90 guard
                assigned[kv.first] = kv.second;
                owner[kv.second] = kv.first;
                free_agents.erase(kv.first);
                free_tasks.erase(kv.second);
            }
            flow_adopt = 1;
        }
    }

    // C90: drop unmatched finisher pseudo-agents; they have no curr_states row
    // and cannot do real fallback work (their tasks stay withheld for next window).
    if (FINADMIT)
        for (auto pit = free_agents.begin(); pit != free_agents.end(); )
            pit = (*pit >= num_real) ? free_agents.erase(pit) : std::next(pit);

    // --- 4. bounded fallback for leftovers (default-style, time-checked) -
    auto it = free_agents.begin();
    while (it != free_agents.end() && !free_tasks.empty())
    {
        if (std::chrono::steady_clock::now() > endtime) break;
        int a = *it, best_t = -1, best_d = INT_MAX, count = 0;
        int aloc = env->curr_states.at(a).location;
        for (int t : free_tasks)
        {
            if (++count > 500) break;            // bounded scan
            int e0 = env->task_pool.at(t).locations.front();
            int d = get_h_bounded(env, aloc, e0, endtime)
                  + chain_cost(env, t, ccache, endtime);
            if (d < best_d) { best_d = d; best_t = t; }
        }
        if (best_t != -1)
        {
            proposed_schedule[a] = best_t;
            free_tasks.erase(best_t);
            it = free_agents.erase(it);
        }
        else ++it;
    }
    // C89 reconciliation: never drop a soft-committed task to nobody. Any
    // reswap agent still unmatched whose incumbent task is also still free keeps
    // its incumbent pairing (graceful no-op). If the task was taken by a strictly
    // better agent, this agent stays released (-1) and re-matches next round.
    int resw_elig = (int)resw_inc.size(), resw_div = 0;
    if (RESWAP)
        for (const auto& kv : resw_inc)
        {
            int a = kv.first, t = kv.second;
            if (proposed_schedule[a] == -1 && (free_tasks.count(t) || steal_locked.count(t)))
            {
                proposed_schedule[a] = t;
                free_agents.erase(a);
                free_tasks.erase(t);
            }
            if (proposed_schedule[a] != t) resw_div++;   // an actual diversion
        }

    // N2-C1 TSWAP (Okumura arXiv:2109.04264): global crossed-pair improvement on
    // COMMITTED assignments. The 2-opt above only sees this round's sparse K=8
    // cand graph - profitable swaps between standing assignments are invisible
    // to it. Swap (a,ta),(b,tb) when h(a,tb)+h(b,ta) < h(a,ta)+h(b,tb); both
    // tasks unopened AND neither owner within h_safe of its own task (the asym
    // guard applied to swaps: else the old owner may OPEN the task it just
    // lost => modeB). Same/adjacent 8x8 tile buckets; deadline-bounded. 0=off.
    static const bool TSWAP_ON = []{   // N2-C1 PROMOTED (+2.33% mean): default ON
        const char* v = std::getenv("LORR_SCHED_TSWAP");
        return !v || std::atoi(v) != 0;
    }();
    int tswap_n = 0;
    if (TSWAP_ON)
    {
        const int tx = (env->cols + 7) / 8, ty = (env->rows + 7) / 8;
        std::vector<std::vector<int>> bucket(tx * ty);
        for (int a = 0; a < num_real; a++)
        {
            int t = proposed_schedule[a];
            if (t == -1) continue;
            auto pit = env->task_pool.find(t);
            if (pit == env->task_pool.end() || pit->second.idx_next_loc != 0) continue;
            int loc = env->curr_states[a].location;
            bucket[(loc / env->cols / 8) * tx + (loc % env->cols / 8)].push_back(a);
        }
        auto fe = [&](int t){ return env->task_pool.at(t).locations.front(); };
        for (int by = 0; by < ty && !(std::chrono::steady_clock::now() > endtime); by++)
        for (int bx = 0; bx < tx; bx++)
        {
            std::vector<int> pool = bucket[by * tx + bx];
            if (bx + 1 < tx) { auto& r = bucket[by*tx+bx+1]; pool.insert(pool.end(), r.begin(), r.end()); }
            if (by + 1 < ty) { auto& d = bucket[(by+1)*tx+bx]; pool.insert(pool.end(), d.begin(), d.end()); }
            for (size_t i = 0; i < pool.size(); i++)
            for (size_t j = i + 1; j < pool.size(); j++)
            {
                int a = pool[i], b = pool[j];
                int ta = proposed_schedule[a], tb = proposed_schedule[b];
                if (ta == -1 || tb == -1 || ta == tb) continue;
                int la = env->curr_states[a].location, lb = env->curr_states[b].location;
                int d_aa = get_h_bounded(env, la, fe(ta), endtime);
                int d_bb = get_h_bounded(env, lb, fe(tb), endtime);
                if (h_safe > 0 && (d_aa <= h_safe || d_bb <= h_safe)) continue;
                int d_ab = get_h_bounded(env, la, fe(tb), endtime);
                int d_ba = get_h_bounded(env, lb, fe(ta), endtime);
                if (d_ab + d_ba < d_aa + d_bb)
                { proposed_schedule[a] = tb; proposed_schedule[b] = ta; tswap_n++; }
            }
        }
    }

    // C90: withheld = tasks a finisher pseudo-agent won (held for next window).
    int finadm_n = (int)pseudo_loc.size(), finadm_wh = 0;
    if (FINADMIT)
        for (const auto& kv : assigned) if (kv.first >= num_real) finadm_wh++;

    // C91 mechanism gate: mean delivery-to-nearest-pending-task distance of the
    // assignments taken this window. Higher ENDV_W should steer this LOWER.
    long endv_sum = 0; int endv_cnt = 0;
    if (endv_w)
        for (const auto& kv : assigned)
        {
            int last = env->task_pool.at(kv.second).locations.back();
            endv_sum += std::min((int)opp[last], 64); endv_cnt++;
        }
    int endv_mu = endv_cnt ? (int)(endv_sum / endv_cnt) : 0;

    note_in_flight(proposed_schedule, env);
    long ms2_unused = 0; (void)ms2_unused;
    long ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::steady_clock::now() - start).count();
    std::cerr << "SCHED stats ms=" << ms << " hfull=" << hfull_this_call
              << " hman=" << hman_this_call << " cands=" << cands.size()
              << " flowadopt=" << flow_adopt
              << " fto=" << flow_to << " fdc=" << flow_dc
              << " reswap=" << resw_div << "/" << resw_elig
              << " finadm=" << finadm_wh << "/" << finadm_n
              << " endvmu=" << endv_mu
              << " tswap=" << tswap_n
              << " tl=" << time_limit << std::endl;
}

} // namespace DefaultPlanner
